#!/usr/bin/env python3
"""クラウド走行の判定を1画面で出す（result-details.json 不要・log + mcap だけ）。

    python3 aichallenge/utils/cloud_verdict.py ~/aichallenge-archive/cloud-XXXX 50 51 52
    python3 aichallenge/utils/cloud_verdict.py ~/aichallenge-archive/cloud-XXXX 56 vs 57

出すもの:
  1. スコアボード（自車/他車の周回・進行・低速率）＋ 制御周期の健全性
  2. v<4 / 1.39m/s 罰ピン / 低速エピソードの失点台帳（交通 vs 単独・s帯別）
  3. 脱出ラッチ①② の陽性対照（🧭と🚧が同一秒に出ないか・🚧発火の空き分布）
  4. 発進の横寄せ③ の基準値（t=5..16s の d2 最接近）

【1本対1本で読める差の下限・run50-55(同一ビルド6本)の実測】
クラウドは1枠1本なので比較は常に n=1 対 n=1。同一ビルドのばらつきは:
    総秒     sd 14.7  → |1本差| の sd 20.7  → 2σ = 41.5秒
    v<4 秒   sd 16.0  → |1本差| の sd 22.6  → 2σ = 45.2秒
    1.39ピン sd  7.7  → |1本差| の sd 10.9  → 2σ = 21.8秒
**これを超えない差は「効いた」と読んではいけない。**
★裏づけ: 2026-08-24 のスモーク REL 310.1s vs REL2 298.8s（-11.3秒・wall 5.1→0）は
  ①②が2本とも一度も発火しておらず**コード差ゼロの帰無ペア**だった。-11.3秒は 0.5σ。
"""
import argparse, collections, math, os, re, struct, sys
import numpy as np

SIG2 = {"tot": 41.5, "v4": 45.2, "pin": 21.8}
REF = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/traj_mincurv_t48.csv")


def load_ref():
    rows = []
    for ln in open(os.path.normpath(REF)):
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        p = ln.split(";") if ";" in ln else ln.split(",")
        try:
            rows.append((float(p[1]), float(p[2])))
        except ValueError:
            pass
    R = np.array(rows)
    S = np.concatenate([[0], np.cumsum(np.hypot(np.diff(R[:, 0]), np.diff(R[:, 1])))])
    return R, S


REFXY, REFS = load_ref()
L = REFS[-1]


def s_of(x, y):
    return REFS[((REFXY[:, 0] - x[:, None]) ** 2 + (REFXY[:, 1] - y[:, None]) ** 2).argmin(1)]


def lat_of(x, y):
    """参照線からの符号つき横位置[m]（左が正）。③の陽性対照その2に使う。"""
    j = ((REFXY[:, 0] - x[:, None]) ** 2 + (REFXY[:, 1] - y[:, None]) ** 2).argmin(1)
    j2 = np.minimum(j + 1, len(REFXY) - 1)
    tx = REFXY[j2, 0] - REFXY[j, 0]
    ty = REFXY[j2, 1] - REFXY[j, 1]
    n = np.hypot(tx, ty) + 1e-9
    return ((x - REFXY[j, 0]) * (-ty) + (y - REFXY[j, 1]) * tx) / n


def unwrap(s):
    o = s.copy()
    off = 0.0
    for k in range(1, len(s)):
        d = s[k] - s[k - 1]
        if d < -L / 2:
            off += L
        elif d > L / 2:
            off -= L
        o[k] = s[k] + off
    return o


def load_bag(path):
    """ego(t,x,y,v) / 他車 / 速度指令 を返す。control_cmd は IDL 未対応なので生CDRで読む。"""
    from mcap.reader import make_reader
    from mcap_ros2.reader import read_ros2_messages
    cmd = []
    with open(path, "rb") as f:
        for _, _, rec in make_reader(f).iter_messages(topics=["/control/command/control_cmd"]):
            if len(rec.data) >= 48:
                cmd.append((rec.log_time / 1e9, struct.unpack_from("<f", rec.data, 36)[0]))
    ego, veh = [], {}
    for m in read_ros2_messages(path, topics=["/localization/kinematic_state",
                                              "/v2x/vehicle_positions"]):
        t = m.log_time_ns / 1e9
        if m.channel.topic.endswith("kinematic_state"):
            p = m.ros_msg.pose.pose.position
            v = m.ros_msg.twist.twist.linear
            q = m.ros_msg.pose.pose.orientation
            ego.append((t, p.x, p.y, math.hypot(v.x, v.y), 2 * math.atan2(q.z, q.w)))
        else:
            for vv in (getattr(m.ros_msg, "vehicles", None) or []):
                p = getattr(vv, "position", vv)
                vid = str(getattr(vv, "vehicle_id", getattr(vv, "id", None)))
                veh.setdefault(vid, []).append((t, float(p.x), float(p.y)))
    return (np.array(ego), {k: np.array(v) for k, v in veh.items()},
            np.array(cmd) if cmd else np.zeros((0, 2)))


def rival_dist(ego, veh):
    """自車と一致するスロットを除いた最寄り他車距離。他車bagでは自分がスロット1に入る。"""
    t = ego[:, 0]
    out = {}
    for k, q in veh.items():
        xi = np.interp(t, q[:, 0], q[:, 1])
        yi = np.interp(t, q[:, 0], q[:, 2])
        d = np.hypot(ego[:, 1] - xi, ego[:, 2] - yi)
        if d.mean() < 1.0:      # 自分自身
            continue
        out[k] = d
    return out


def analyse(run_dir, n):
    log = os.path.join(run_dir, f"autoware({n}).log")
    bag = os.path.join(run_dir, f"rosbag2_autoware({n}).mcap")
    # 【ローカル走行も同じ器で読む・2026-08-24】③の合格条件は機構量2つで、
    # ローカルの3台グリッドでも同じ量が測れる（このハーネスは発進とグリッド依存の
    # 機構専用なので、③はまさにここで測るのが筋）。
    # ⚠️ 相手はクラウドと別物（P2 はフル Autoware のクローン）なので、**クラウドの
    #    基準値をそのまま当てないこと**。ローカルは必ず両腕を走らせて比較する。
    if not os.path.exists(log):
        alt_log = os.path.join(run_dir, str(n), "d1", "autoware.log")
        alt_bag = os.path.join(run_dir, str(n), "d1", "rosbag2_autoware",
                               "rosbag2_autoware_0.mcap")
        if os.path.exists(alt_log):
            log, bag = alt_log, alt_bag
    ego, veh, cmd = load_bag(bag)
    t = ego[:, 0] - ego[0, 0]
    v = ego[:, 3]
    dt = np.clip(np.concatenate([np.diff(ego[:, 0]), [0]]), 0, 1)
    es = unwrap(s_of(ego[:, 1], ego[:, 2]))
    rd = rival_dist(ego, veh)
    dmin = np.min(np.array(list(rd.values())), 0) if rd else np.full(len(t), 99.0)

    r = {"run": n, "dur": t[-1], "prog": es[-1] - es[0]}
    r["laps"] = r["prog"] / L
    r["v_mean"] = v.mean()
    r["v1"] = dt[v < 1.0].sum()
    r["v4"] = dt[v < 4.0].sum()
    r["pin"] = dt[(v > 1.30) & (v < 1.48)].sum()

    # 他車
    r["rivals"] = {}
    # 【通過時の実測横分離・2026-08-25】閾値統一（r_safe_lat 1.8 / pass_clearance 1.7 →
    # lane_min_clearance+0.15=1.45）の合格線。**下げた結果「通ったが 1.30 を割った」を
    # 捕まえる唯一の量**。並走中（|Δs|<2.0m）の全サンプルで ego と相手の参照線横位置の差を取る。
    # ⚠️ BT の TRUE_rival_clearance は使わない（BT は MPPI 構成では影・
    #    [[bt_tactics_are_a_shadow_under_mppi]]）。ここは mcap の位置だけから出す。
    # ⚠️ 横位置は参照線基準の符号つき。中心間の横差 = |lat_e - lat_r|。物理限界 1.30 = 半幅の和。
    kSideBySideM = 2.0
    kPhysicalMinM = 1.30
    ego_lat_all = lat_of(ego[:, 1], ego[:, 2])
    ego_s_mod = np.mod(es, L)
    sep_all = []          # (t, s, sep, rival)
    for k, q in sorted(veh.items()):
        xi = np.interp(t + ego[0, 0], q[:, 0], q[:, 1])
        yi = np.interp(t + ego[0, 0], q[:, 0], q[:, 2])
        if np.hypot(ego[:, 1] - xi, ego[:, 2] - yi).mean() < 1.0:
            continue
        rs = unwrap(s_of(q[:, 1], q[:, 2]))
        r["rivals"][k] = (rs[-1] - rs[0]) / L
        # 並走サンプル（ego の時刻へ補間した相手位置で評価）
        r_s = s_of(xi, yi)
        ds = r_s - ego_s_mod
        ds = np.where(ds < -L / 2, ds + L, np.where(ds > L / 2, ds - L, ds))
        side = np.abs(ds) < kSideBySideM
        if side.any():
            r_lat = lat_of(xi[side], yi[side])
            sep = np.abs(ego_lat_all[side] - r_lat)
            for tt, ss, sp in zip(t[side], ego_s_mod[side], sep):
                sep_all.append((float(tt), float(ss), float(sp), k))
    r["sep_n"] = len(sep_all)
    if sep_all:
        sp = np.array([x[2] for x in sep_all])
        k_min = int(sp.argmin())
        r["sep_min"] = float(sp[k_min])
        r["sep_min_t"] = sep_all[k_min][0]
        r["sep_min_s"] = sep_all[k_min][1]
        r["sep_min_rival"] = sep_all[k_min][3]
        r["sep_p10"] = float(np.percentile(sp, 10))
        r["sep_ok_pct"] = 100.0 * float(np.mean(sp >= kPhysicalMinM))
        # 1.30 を割ったサンプル数 → 秒（ego サンプル間隔で換算）
        dt_med = float(np.median(np.diff(t))) if len(t) > 2 else 0.0
        r["sep_bad_sec"] = float(np.sum(sp < kPhysicalMinM)) * dt_med
    else:
        r["sep_min"] = r["sep_min_t"] = r["sep_min_s"] = r["sep_p10"] = None
        r["sep_min_rival"] = None
        r["sep_ok_pct"] = None
        r["sep_bad_sec"] = 0.0

    # ③ 発進: t=5..16s の d2 最接近
    r["d2_min"] = None
    if "d2" in rd:
        w = (t >= 5) & (t <= 16)
        if w.any():
            r["d2_min"] = float(rd["d2"][w].min())
    r["start25"] = float(np.interp(25.0, t, es - es[0]))
    # ③陽性対照その2: 発進窓(走行0-30m = start_dash_end_m)で寄せが**実際に出たか**。
    # ⚠️ これを見ないと「最接近だけ改善して寄せを殺しただけ」を合格にしてしまう
    #    （[[overlap_hold_holds_a_zero_target]]: 保持型は 0 を保って無処置になる）。
    #    指令ではなく実現した横位置で測る（指令が出ても追従できなければ意味がないため）。
    win = (es - es[0] <= 30.0)
    if win.any():
        el = lat_of(ego[win, 1], ego[win, 2])
        k = np.abs(el).argmax()
        r["dash_peak"] = float(el[k])
        r["dash_t"] = float(t[win][k])
    else:
        r["dash_peak"] = r["dash_t"] = None

    # 罰ピン区間の分類（発生1秒前に他車<3m なら接触、そうでなければ壁）
    pin = (v > 1.30) & (v < 1.48)
    r["pin_traffic"] = r["pin_wall"] = r["start_pin"] = 0.0
    r["pin_by_s"] = collections.Counter()
    k = 0
    while k < len(t):
        if not pin[k]:
            k += 1
            continue
        j = k
        while j < len(t) and (pin[j] or (j + 8 < len(t) and pin[j:j + 8].any())):
            j += 1
        dur = dt[k:j].sum()
        if dur > 1.0:
            near = dmin[max(0, k - 30):k + 1].min()
            if near < 3.0:
                r["pin_traffic"] += dur
            else:
                r["pin_wall"] += dur
            r["pin_by_s"][int(np.mod(es[k], L) // 20) * 20] += dur
            # 発進窓で罰を食ったか。③の評価はこれで層別する。
            # ⚠️ 2.064m は**幾何の接触域**であって罰の閾値ではない。実測では
            #    最接近 1.86m は罰なし・1.74-1.80m は罰あり＝境界は 1.80-1.86m の間。
            #    「最接近が接触域に入った」ではなく「**罰が出たか**」で分けること。
            if t[k] < 20.0:
                r["start_pin"] += dur
        k = max(j, k + 1)

    # 低速エピソードの失点（6.9m/s 基準）
    r["ep_loss"] = r["ep_traffic"] = r["ep_solo"] = 0.0
    slow = v < 4.0
    k = 0
    while k < len(t):
        if not slow[k]:
            k += 1
            continue
        j = k
        while j < len(t) and (slow[j] or (j + 15 < len(t) and slow[j:j + 15].any())):
            j += 1
        dur = dt[k:j].sum()
        loss = dur - max(es[j - 1] - es[k], 0) / 6.9
        if loss > 1.0:
            r["ep_loss"] += loss
            if float(np.median(dmin[k:j])) < 8.0:
                r["ep_traffic"] += loss
            else:
                r["ep_solo"] += loss
        k = max(j, k + 1)

    # ---- ログ由来 ----
    txt = open(log, errors="ignore").read()
    # セレクタ構成では publisher 周期は当てにならない（40Hz固定の control_selector が出る）。
    # 判定は制御器自身の `Ave:` 行で行う。⚠️ 走り出しの数行は移動平均が立ち上がる途中なので
    # **最小を取ってはいけない**（健全な走行でも 10Hz 台を拾って誤警報になる）。
    # 走行全体の平均＝最後の Ave 行を使い、瞬間最悪は同じ行の「最悪」を別に出す。
    # ⚠️ 同じ行の「最悪」は走行開始からの**走破的な最小**なので、健全な走行でも
    #    起動直後の 0.1Hz を最後まで引きずる。判定には使えないので出さない。
    hz = re.findall(r"\[mppi\] Ave: ([0-9.]+) Hz", txt)
    r["hz"] = float(hz[-1]) if hz else None
    # ①② 陽性対照
    sec = collections.defaultdict(set)
    for m in re.finditer(r"\[(1[0-9]{9})\.[0-9]+\] \[[a-z_.]+\]: (🧭 コース向きから[0-9]+度ずれ（上限|"
                         r"🚧 前方 [0-9.]+m \(<|🧭🚧 )", txt):
        sec[m.group(1)].add("🧭" if m.group(2).startswith("🧭 ") else
                            ("🚧" if m.group(2).startswith("🚧") else "抑止"))
    r["latch_same_sec"] = sum(1 for k2, s in sec.items() if "🧭" in s and "🚧" in s)
    r["abort"] = len(re.findall("後退を打ち切り前進で向きを直す", txt))
    r["suppress_new"] = len(re.findall("打ち切ると動ける方向が無くなるので後退を続ける", txt))
    r["suppress_old"] = len(re.findall("後退は打ち切らない", txt))
    fwd = [float(x) for x in re.findall(r"🚧 前方 ([0-9.]+)m \(<", txt)]
    r["fwd_fire"] = len(fwd)
    r["fwd_roomy"] = sum(1 for x in fwd if x >= 1.0)
    r["escape"] = len(re.findall("スタックを検知", txt))
    return r


def show(rs):
    print("=" * 100)
    print("1. スコアボード ＋ 制御周期")
    print(f"{'run':>5} {'総秒':>7} {'周回':>6} {'v_mean':>7} {'v<1':>7} {'v<4':>7} "
          f"{'制御Hz':>8} {'他車の周回':>22}")
    for r in rs:
        riv = " ".join(f"{k}={v:.2f}" for k, v in r["rivals"].items())
        hz = (f"{r['hz']:.2f}" if r["hz"] else "n/a")
        # 健全域は実測 29.9-30.2Hz。CPU が足りない走行は 25-28Hz へ落ちる
        # （[[reboot_restores_control_rate]]）。29.0 を割ったら A/B に使わない。
        warn = " ⚠️周期低下＝A/B不可" if r["hz"] and r["hz"] < 29.0 else ""
        print(f"{str(r['run']):>5} {r['dur']:7.1f} {r['laps']:6.2f} {r['v_mean']:7.2f} "
              f"{r['v1']:7.1f} {r['v4']:7.1f} {hz:>8} {riv:>22}{warn}")
    print("\n" + "=" * 100)
    print("2. 失点台帳")
    print(f"{'run':>5} {'1.39ピン':>9} {'うち接触':>9} {'うち壁':>8} "
          f"{'低速失点':>9} {'交通':>8} {'単独':>8} {'ピンのs帯上位':>20}")
    for r in rs:
        top = " ".join(f"s{s}:{x:.0f}" for s, x in r["pin_by_s"].most_common(3))
        print(f"{str(r['run']):>5} {r['pin']:9.1f} {r['pin_traffic']:9.1f} {r['pin_wall']:8.1f} "
              f"{r['ep_loss']:9.1f} {r['ep_traffic']:8.1f} {r['ep_solo']:8.1f} {top:>20}")
    print("\n" + "=" * 100)
    print("3. 脱出ラッチ①② の陽性対照")
    print(f"{'run':>5} {'🧭と🚧が同一秒':>15} {'🧭打ち切り':>10} {'新抑止':>7} {'旧抑止':>7} "
          f"{'🚧発火':>7} {'うち空き>=1.0m':>14} {'スタック検知':>12}")
    for r in rs:
        pct = f"{r['fwd_roomy']}/{r['fwd_fire']}" + (
            f" ({100*r['fwd_roomy']/r['fwd_fire']:.0f}%)" if r["fwd_fire"] else "")
        ok = "✅0" if r["latch_same_sec"] == 0 else f"❌{r['latch_same_sec']}"
        print(f"{str(r['run']):>5} {ok:>15} {r['abort']:10d} {r['suppress_new']:7d} "
              f"{r['suppress_old']:7d} {r['fwd_fire']:7d} {pct:>14} {r['escape']:12d}")
    print("  合格: 同一秒=0 かつ 🚧発火のうち空き>=1.0m が 0%（改修前は 59%）")
    print("  ⚠️ 脱出相に入らなければ全部 0 になる。0 は「合格」ではなく「未測定」")
    print("\n" + "=" * 100)
    print("4. 発進③ の基準値")
    print(f"{'run':>5} {'①d2最接近':>10} {'判定':>8} {'②寄せの実現ピーク':>17} {'到達t':>7} "
          f"{'判定':>8} {'発進25s進行m':>13}")
    for r in rs:
        d, pk = r["d2_min"], r["dash_peak"]
        j1 = ("—" if d is None else
              ("★罰%.0fs" % r["start_pin"]) if r["start_pin"] > 0 else
              "clear" if d > 2.2 else "接触域だが罰なし")
        # 改修前の実測ピークは 1.93-4.19m（6/6）。1.2 を割ったら寄せが潰れている。
        j2 = ("—" if pk is None else
              "✅出た" if abs(pk) >= 1.8 else
              "灰色" if abs(pk) >= 1.2 else "❌寄せ死")
        print(f"{str(r['run']):>5} {('%.2f' % d) if d else 'n/a':>10} {j1:>8} "
              f"{('%+.2f' % pk) if pk is not None else 'n/a':>17} "
              f"{('%.1f' % r['dash_t']) if r['dash_t'] is not None else '—':>7} {j2:>8} "
              f"{r['start25']:13.1f}")
    print("  改修前の実測: ①13走行中9本が <2.064m・最接近時の縦gap 0.55-0.69m＝真横")
    print("                ②寄せの実現ピークは -2.1〜-4.1m（指令 -2.30m は出ていた）")
    print("  ③の合格は**①②の同時達成**: ①>2.2m かつ ②|ピーク|>=1.8m（改修前は6/6が1.93-4.19m）。")
    print("  ⚠️ ①だけ良くなって②が 0 に潰れていたら、それは**寄せを殺しただけ**で不合格。")
    print("  ・到達t は改修前 9.7-15.5s。据え置き案では相手が外れるまで待つので**後ろへ動くのが正常**。")
    print("    到達t が動かないまま①だけ改善していたら、効いているのは寄せの抑制ではない。")
    print("\n" + "=" * 100)
    print("5. 通過時の実測横分離（|Δs|<2.0m の並走サンプル・中心間・参照線基準）")
    print(f"{'run':>5} {'並走n':>6} {'最小m':>7} {'p10':>6} {'>=1.30の割合':>12} {'<1.30の秒':>9} "
          f"{'最小の時刻':>9} {'最小のs':>8} {'相手':>4} {'判定':>8}")
    for r in rs:
        if r["sep_n"] == 0:
            print(f"{str(r['run']):>5} {0:6d}  並走なし＝未測定")
            continue
        ok = r["sep_ok_pct"]
        j = "✅100%" if ok >= 100.0 - 1e-9 else ("❌割込" if r["sep_min"] < 1.30 else "—")
        print(f"{str(r['run']):>5} {r['sep_n']:6d} {r['sep_min']:7.2f} {r['sep_p10']:6.2f} "
              f"{ok:11.1f}% {r['sep_bad_sec']:9.1f} {r['sep_min_t']:9.1f} {r['sep_min_s']:8.0f} "
              f"{str(r['sep_min_rival']):>4} {j:>8}")
    print("  合格: >=1.30 が 100%。物理限界 1.30 = 半幅の和。**下げた閾値で「通ったが割った」を捕まえる唯一の量**。")
    print("  ⚠️ V2X の位置は量子化が粗い（最大 ~0.1m）ので、1.30-1.40 の帯は灰色として読むこと。")
    print("  ⚠️ 並走n=0 は合格ではなく**未測定**（相手と並ばなかっただけ）。")


def pair(a, b):
    print("\n" + "=" * 100)
    print(f"A/B: run{a['run']} → run{b['run']}   ⚠️ n=1 対 n=1")
    for key, lab, s2 in [("dur", "総秒", SIG2["tot"]), ("v4", "v<4秒", SIG2["v4"]),
                         ("pin", "1.39ピン秒", SIG2["pin"])]:
        d = b[key] - a[key]
        verd = "**雑音の中（読めない）**" if abs(d) <= s2 else f"2σ({s2})を超える"
        print(f"  {lab:10s} {a[key]:7.1f} → {b[key]:7.1f}   差 {d:+7.1f}   {verd}")
    print("  ★同一ビルドの帰無ペアでも総秒は 11.3秒動いた。符号だけで読まないこと。")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("runs", nargs="+", help="走行番号。'A vs B' で2本比較")
    a = ap.parse_args()
    # ⚠️ ローカル走行は `20260824-225832` 形式なので int にしない（クラウドは番号）
    def _id(x):
        return int(x) if x.isdigit() else x
    if "vs" in a.runs:
        i = a.runs.index("vs")
        ns = [_id(x) for x in a.runs[:i] + a.runs[i + 1:]]
    else:
        ns = [_id(x) for x in a.runs]
    rs = [analyse(a.run_dir, n) for n in ns]
    show(rs)
    if "vs" in a.runs and len(rs) == 2:
        pair(rs[0], rs[1])


if __name__ == "__main__":
    main()
