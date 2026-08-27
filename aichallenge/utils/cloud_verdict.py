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
    # 捕まえる唯一の量**。
    # ⚠️ BT の TRUE_rival_clearance は使わない（BT は MPPI 構成では影・
    #    [[bt_tactics_are_a_shadow_under_mppi]]）。ここは mcap の位置だけから出す。
    # ⚠️【参照線基準は不合格・2026-08-25 陽性対照で判明】最初の版は参照線の横位置の差
    #    |lat_e - lat_r| で測ったが、cloud run53 で最小 0.00m（s=0＝継ぎ目）、ローカルで
    #    0.01-0.03m が出た。中心間 0.00 は物理的にありえない。折り目と高曲率で最近傍点の
    #    接線が食い違うため。**自車の車体座標系**（odom のヨー）で相手を回し、
    #    縦 |along|<2.0 のとき横 |lat| を取る。これなら投影の誤りが入らない。
    # ⚠️ 重なり窓は 2.5m。バンパー接触は中心間 ≈2.06m（車長）で起きるので 2.0 だと
    #    追突の瞬間が窓の外に落ちる（050254 の発進 crash 2件がこれで「真横10m」と出た）。
    kSideBySideM = 2.5
    kPhysicalMinM = 1.30
    yaw = ego[:, 4]
    cy, sy = np.cos(yaw), np.sin(yaw)
    ego_s_mod = np.mod(es, L)
    sep_all = []          # (t, s, sep, rival, along)
    overlap_entries = []  # (t0, s0, rival, 10秒の進行m)
    for k, q in sorted(veh.items()):
        xi = np.interp(t + ego[0, 0], q[:, 0], q[:, 1])
        yi = np.interp(t + ego[0, 0], q[:, 0], q[:, 2])
        if np.hypot(ego[:, 1] - xi, ego[:, 2] - yi).mean() < 1.0:
            continue
        rs = unwrap(s_of(q[:, 1], q[:, 2]))
        r["rivals"][k] = (rs[-1] - rs[0]) / L
        dx, dy = xi - ego[:, 1], yi - ego[:, 2]
        along = cy * dx + sy * dy
        latd = np.abs(-sy * dx + cy * dy)
        side = np.abs(along) < kSideBySideM
        for tt, ss, sp, al in zip(t[side], ego_s_mod[side], latd[side], along[side]):
            sep_all.append((float(tt), float(ss), float(sp), k, float(al)))
        # 【主1: 並走に入った瞬間から10秒の進行距離・2026-08-25 事前登録】
        # 入口 = その相手との重なり(|along|<2.5)が False→True に変わった ego サンプル。
        # 窓は**固定長 10秒**（エピソード長で条件づけると [[overlap_hold_holds_a_zero_target]] の
        # コライダーになる）。V2X の量子化で出入りがちらつくので、直前の離脱から 1.0秒未満の
        # 再進入は同じエピソードとして数えない（デバウンス。窓の起点は最初の進入のまま）。
        ent = np.where(side & ~np.concatenate([[False], side[:-1]]))[0]
        last_exit_t = -1e9
        for k0 in ent:
            if k0 == 0:
                continue
            if t[k0] - last_exit_t < 1.0:
                # 直前の離脱時刻を更新して継続扱い
                pass
            else:
                t0 = float(t[k0])
                if t0 + 10.0 <= t[-1]:
                    prog = float(np.interp(t0 + 10.0, t, es) - es[k0])
                    overlap_entries.append((t0, float(ego_s_mod[k0]), k, prog))
            # この進入エピソードの離脱時刻
            j = k0
            while j < len(side) and side[j]:
                j += 1
            last_exit_t = float(t[min(j, len(t) - 1)])
    r["sep_n"] = len(sep_all)
    r["sep_all"] = sep_all
    r["ov_entries"] = overlap_entries
    if overlap_entries:
        pr = np.array([x[3] for x in overlap_entries])
        r["ov_n"] = len(pr)
        r["ov_prog_mean"] = float(pr.mean())
        r["ov_prog_med"] = float(np.median(pr))
        r["ov_prog_min"] = float(pr.min())
        r["ov_prog_sum"] = float(pr.sum())
    else:
        r["ov_n"] = 0
        r["ov_prog_mean"] = r["ov_prog_med"] = r["ov_prog_min"] = r["ov_prog_sum"] = None
    # 【真横と追突を分ける・2026-08-25】|along|<2.0 は真後ろ（along≈1.9, lat≈0 ＝ バンパー接触）も
    # 含む。通過の横余裕は **真横 |along|<1.0** で見る。追突は別の量（1.39ピンの接触分類）。
    abeam = [x for x in sep_all if abs(x[4]) < 1.0]
    r["abeam_n"] = len(abeam)
    if abeam:
        ab = np.array([x[2] for x in abeam])
        r["abeam_min"] = float(ab.min())
        r["abeam_p10"] = float(np.percentile(ab, 10))
        r["abeam_ok_pct"] = 100.0 * float(np.mean(ab >= kPhysicalMinM))
        dt_med = float(np.median(np.diff(t))) if len(t) > 2 else 0.0
        r["abeam_bad_sec"] = float(np.sum(ab < kPhysicalMinM)) * dt_med
        r["abeam_sec"] = len(ab) * dt_med
    else:
        r["abeam_min"] = r["abeam_p10"] = r["abeam_ok_pct"] = None
        r["abeam_bad_sec"] = 0.0
        r["abeam_sec"] = 0.0
    if sep_all:
        sp = np.array([x[2] for x in sep_all])
        k_min = int(sp.argmin())
        r["sep_min"] = float(sp[k_min])
        r["sep_min_t"] = sep_all[k_min][0]
        r["sep_min_s"] = sep_all[k_min][1]
        r["sep_min_rival"] = sep_all[k_min][3]
        r["sep_p10"] = float(np.percentile(sp, 10))
        r["sep_ok_pct"] = 100.0 * float(np.mean(sp >= kPhysicalMinM))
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
    pin_onsets = []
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
            pin_onsets.append(float(t[k]))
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

    # 【crash × 横分離の突き合わせ・2026-08-25】停止規則は「大きさ」でなく「機構」で書く
    # （[[local_crash_noise_floor_is_0_to_30s]]: 同一挙動4本で crash 0〜30秒）。
    # 「近く通した瞬間に当たった」だけを捕まえる: crash の ±2秒に横分離 <1.45 の並走があるか。
    # ⚠️ penalty_events の race_time はレース時計、t は bag 起点。直近の罰ピン開始時刻で位置合わせする
    #    （crash 罰は必ず 1.39m/s ピンを作るので、±5秒以内の最寄りピン開始を crash 時刻とみなす）。
    r["crash_x_sep"] = []
    det = None
    for cand in (os.path.join(run_dir, str(n), "d1-result-details.json"),
                 os.path.join(run_dir, str(n), "d1", "d1-result-details.json")):
        if os.path.exists(cand):
            det = cand
            break
    if det:
        try:
            import json
            ev = json.load(open(det)).get("penalty_events") or []
        except Exception:
            ev = []
        for e in ev:
            if not isinstance(e, dict) or e.get("kind") != "crash":
                continue
            rt = float(e.get("race_time", -1))
            # bag 起点との位置合わせ: 最寄りのピン開始（±5秒）
            cands = [o for o in pin_onsets if abs(o - rt) <= 5.0]
            tc = min(cands, key=lambda o: abs(o - rt)) if cands else None
            win = [x for x in sep_all if tc is not None and abs(x[0] - tc) <= 2.0]
            # 型は「中心間距離が最小のサンプル」の縦位置で決める。
            # 真横（|along|<1.0）で最小なら「近く通した接触」、そうでなければ追突型。
            # ⚠️ 窓内に真横サンプルが1つでもあれば真横型、とすると発進の追突を誤分類する。
            best = min(win, key=lambda x: math.hypot(x[4], x[2]), default=None)
            near = None if best is None else float(math.hypot(best[4], best[2]))
            near_lat = None if best is None else best[2]
            near_along = None if best is None else best[4]
            r["crash_x_sep"].append((rt, tc, near, e.get("duration", 0.0), near_lat, near_along, None if best is None else best[3]))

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
    # 【中央値で判定・2026-08-26】末尾の Ave 窓が脱出直後だと 15Hz 台の人工物になる（run74 末尾 15.86）。
    # クラウド run60-74 の全窓を見ると、29.5 割れは「起動直後の1窓」か「脱出直後」だけで、中央値は全本 29.99-30.00。
    r["hz"] = float(sorted(float(x) for x in hz)[len(hz) // 2]) if hz else None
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
    # ⚠️ 🚧（前進の速度を出さない）は BT 軌道の点速度を 0 にするだけで、MPPI 構成では
    #    executor が ESCAPE_FWD_SPEED 定数で走るため**車に届かない**（影）。
    #    [[bt_tactics_are_a_shadow_under_mppi]]。ここでは数えない。
    r["escape"] = len(re.findall("スタックを検知", txt))
    # 生きている側（core/escape_executor.py）の陽性対照:
    #   FWD 相が動かないまま切り替わった回数（travelled<0.10m）、クールダウンで要求を捨てた回数
    seg = re.findall(r"Escape phase switched (FWD->REV|REV->FWD) \(segment elapsed=([0-9.]+)s, travelled=([0-9.]+)m", txt)
    r["fwd_dead"] = sum(1 for d, _, tr in seg if d == "FWD->REV" and float(tr) < 0.10)
    r["fwd_dead_sec"] = sum(float(el) for d, el, tr in seg if d == "FWD->REV" and float(tr) < 0.10)
    r["cooldown_drop"] = len(re.findall("still in cooldown; ignoring", txt))
    r["escape_fin"] = len(re.findall("Reverse escape finished", txt))

    # 【クラウドの継続評価・2026-08-25 利用者判断】1本ごとに判定しない。ビルドごとに積む列。
    # 時刻つきで拾い、**レース時間内か**で層別する（run60 の ①発火は +390s＝総秒314の外だった）。
    t_bag0 = ego[0, 0]
    t_end = t_bag0 + float(t[-1])
    def stamped(pattern):
        out = []
        for m in re.finditer(r"\[(1[0-9]{9}\.[0-9]+)\] \[[a-z_.]+\]: (" + pattern + ")", txt):
            out.append((float(m.group(1)), m.group(2)))
        return out
    def in_race(ts):
        return t_bag0 - 5.0 <= ts <= t_end
    # 脱出エピソード: Escape started → Reverse escape finished。切り返し回数 = 間の phase switched。
    ev = (stamped(r"Escape started \(dir=[A-Z]+\)") +
          stamped(r"Escape phase switched [A-Z]+->[A-Z]+ \(segment elapsed=[0-9.]+s, travelled=[0-9.]+m[^)]*\)") +
          stamped(r"Reverse escape finished: [^(]*\([^)]*\)"))
    ev.sort()
    episodes = []          # (t_start, t_fin, n_switch)
    cur = None
    for ts, msg in ev:
        if msg.startswith("Escape started"):
            if cur is not None:
                episodes.append((cur[0], ts, cur[1]))
            cur = [ts, 0]
        elif msg.startswith("Escape phase switched"):
            if cur is not None:
                cur[1] += 1
        elif msg.startswith("Reverse escape finished"):
            if cur is not None:
                episodes.append((cur[0], ts, cur[1]))
                cur = None
    episodes = [e for e in episodes if in_race(e[0])]
    r["ep_n"] = len(episodes)
    r["ep_switch_mean"] = (sum(e[2] for e in episodes) / len(episodes)) if episodes else None
    # エピソードごとの v<1 継続秒（開始-1s〜終了+2s）。run53 型の凍結が出るか
    v1 = []
    for t0_, t1_, _ in episodes:
        w = (ego[:, 0] >= t0_ - 1.0) & (ego[:, 0] <= t1_ + 2.0)
        v1.append(float(dt[w][v[w] < 1.0].sum()))
    r["ep_v1_max"] = max(v1) if v1 else None
    r["ep_v1_sum"] = sum(v1) if v1 else 0.0
    # executor の新しい行（既定 OFF・ON で出す場合のみ）
    r["fwd_stall_cut"] = sum(1 for ts, _ in stamped(r"🔁 前進が空振り[^\n]*") if in_race(ts))
    r["cool_keep"] = sum(1 for ts, _ in stamped(r"冷却中だが直前の後退は[^\n]*") if in_race(ts))
    # ① の発火をレース内/外で分ける
    sup = stamped(r"🧭🚧 向きは[0-9]+度ずれているが前方 [0-9.]+m[^\n]*")
    abt = stamped(r"🧭 コース向きから[0-9]+度ずれ（上限[^\n]*")
    r["sup_in"] = sum(1 for ts, _ in sup if in_race(ts)); r["sup_out"] = len(sup) - r["sup_in"]
    r["abt_in"] = sum(1 for ts, _ in abt if in_race(ts)); r["abt_out"] = len(abt) - r["abt_in"]
    # ② ブースト
    hold = stamped(r"🚀 ブーストを保留: 前方 [0-9.]+m に [0-9.]+m/s[^\n]*")
    r["boost_hold"] = sum(1 for ts, _ in hold if in_race(ts))
    r["boost_fire"] = [float(x) for x in re.findall(r"Boost triggered at [^v]*v=([0-9.]+)m/s", txt)]
    # solve 行の累積（最終行）
    last = None
    for m in re.finditer(r"\[mppi\] solve [^\n]*", txt):
        last = m.group(0)
    def grab(pat):
        if not last: return None
        m = re.search(pat, last)
        return float(m.group(1)) if m else None
    r["solve_floor"] = grab(r"床外し ([0-9.]+)秒"); r["solve_floor_w"] = grab(r"幅も不足 ?([0-9.]+)秒")
    r["solve_wid_ok"] = grab(r"幅不足 通れた([0-9.]+)秒"); r["solve_wid_ng"] = grab(r"通れず([0-9.]+)")
    r["solve_ovl"] = grab(r"並走回避 ([0-9.]+)秒"); r["solve_ovl_room"] = grab(r"余裕内([0-9.]+)")
    r["solve_flip"] = grab(r"反転([0-9]+)"); r["solve_side"] = grab(r"側選択 ([0-9.]+)秒")

    # 【脱出の前進相のラベルを mcap から独立に出す・2026-08-25】
    # 判定式（ログの 📏影 0.8/1.5/2.0/t_z）と**別の情報源**でラベルを付ける。
    # 相の区間はログのタイムスタンプ（REV->FWD → 次の switched/finished）、
    # 前進量は mcap の ego 姿勢を**相の起点のヨーへ射影した符号つき**距離。
    # ラベル（事前固定）: 正常 >=1.0m ／ 空振り <0.3m ／ 灰色 0.3-1.0（分離点の計算から外す）。
    # ⚠️ ログと bag はどちらも ROS 時刻＝オフセット無し（penalty_events の 4.4秒とは別の話）。
    def signed_progress(ta, tb):
        ia = int(np.searchsorted(ego[:, 0], ta)); ib = int(np.searchsorted(ego[:, 0], tb))
        ia = min(max(ia, 0), len(ego) - 1); ib = min(max(ib, 0), len(ego) - 1)
        if ib <= ia:
            return 0.0
        psi0 = ego[ia, 4]
        return float((ego[ib, 1] - ego[ia, 1]) * math.cos(psi0) + (ego[ib, 2] - ego[ia, 2]) * math.sin(psi0))
    sw = sorted(stamped(r"Escape started \(dir=[A-Z]+\)|Escape phase switched [A-Z]+->[A-Z]+[^\n]*|Reverse escape finished[^\n]*"))
    phases = []   # (dir, t0, t1)
    cur_dir, cur_t = None, None
    for ts, msg in sw:
        m = re.match(r"Escape started \(dir=([A-Z]+)\)", msg)
        if m:
            cur_dir, cur_t = m.group(1), ts
            continue
        m = re.match(r"Escape phase switched ([A-Z]+)->([A-Z]+)", msg)
        if m:
            if cur_dir is not None:
                phases.append((cur_dir, cur_t, ts))
            cur_dir, cur_t = m.group(2), ts
            continue
        if msg.startswith("Reverse escape finished") and cur_dir is not None:
            phases.append((cur_dir, cur_t, ts))
            cur_dir, cur_t = None, None
    # 📏影 行（判定式側）: 相ごとに時刻で結びつける
    shadow = stamped(r"📏影[^\n]*")
    fwd_rows = []
    for i, (d, ta, tb) in enumerate(phases):
        if d != "FWD" or not in_race(ta):
            continue
        prog = signed_progress(ta, tb)
        prev_rev = None
        if i > 0 and phases[i - 1][0] == "REV":
            prev_rev = abs(signed_progress(phases[i - 1][1], phases[i - 1][2]))
        label = "正常" if prog >= 1.0 else ("空振り" if prog < 0.3 else "灰色")
        sh = {}
        for ts, msg in shadow:
            if ta - 0.2 <= ts <= tb + 0.5:
                mm = re.search(r"([0-9.]+)s.*?前進量\s*([+-]?[0-9.]+)", msg)
                if "t_z" in msg:
                    mz = re.search(r"t_z=([0-9.]+)", msg)
                    mp = re.search(r"前進量\s*([+-]?[0-9.]+)", msg)
                    if mz: sh["t_z"] = float(mz.group(1))
                    if mp: sh["tz+0.7"] = float(mp.group(1))
                elif mm:
                    sh[mm.group(1) + "s"] = float(mm.group(2))
        fwd_rows.append(dict(t0=ta - t_bag0, dur=tb - ta, prog=prog, prev_rev=prev_rev, label=label, shadow=sh))
    r["fwd_rows"] = fwd_rows
    # 【本物の着手行・c8dd813 以降】`🎯着手 s=.. side=.. v=.. lead=..m/..m/s rlat=.. L=..m room=.. need=..`
    # と ON 腕の per-tick 拒否行 `🚫通れない ... s=..`。帯（地図の通れない帯 ±5m）で数える。
    BANDS = [(58, 64), (70, 78), (91, 93), (102, 125), (148, 167), (184, 191), (230, 240),
             (264, 272), (276, 284), (288, 293), (309, 317), (326, 332)]
    def in_band(sv, m=5.0):
        return any(a - m <= sv <= b + m for a, b in BANDS)
    commits = [(ts, float(mm.group(1))) for ts, msg in stamped(r"🎯着手[^\n]*")
               for mm in [re.search(r"s=([0-9.]+)", msg)] if mm and in_race(ts)]
    r["commit_n"] = len(commits)
    r["commit_band"] = sum(1 for _, sv in commits if in_band(sv))
    r["commit_s"] = [int(sv) for _, sv in commits]
    denies = [float(mm.group(1)) for ts, msg in stamped(r"🚫通れない[^\n]*")
              for mm in [re.search(r"s=([0-9.]+)", msg)] if mm and in_race(ts)]
    r["deny_n"] = len(denies)
    r["deny_band"] = sum(1 for sv in denies if in_band(sv))
    # 【継続ゲートの影・2026-08-27】`🛑影 畳むはず s=.. side=.. L=..m 幅=..<.. lead=..m/..m/s off=.. rel=..(v=.. 上限=..)`
    # 出荷したのは **影だけ**（`pass_gate_hold=False` / `pass_gate_hold_shadow=True`）＝指令は変わらない。
    # 見たいのは「畳むはずだった場所」と「そこで畳んでいたら得だったか」。
    # 得の代理: **その後 12 秒の最低速度**。低ければ下流に失点があった＝畳む価値があった。
    # ⚠️ 影の回数は**上界**（実際に ON にすると畳んだ後は着手し直すまで評価されないので減る）。
    holds = []
    for ts, msg in stamped(r"🛑影 畳むはず[^\n]*"):
        if not in_race(ts):
            continue
        g = {k: re.search(p, msg) for k, p in
             (("s", r"s=([0-9.]+)"), ("rel", r"rel=([-+0-9.]+)"),
              ("lead", r"lead=([0-9.]+)m/([0-9.]+)m/s"))}
        if not g["s"]:
            continue
        tt = ts - t_bag0
        w = (t >= tt) & (t <= tt + 12.0)
        holds.append(dict(
            t=tt, s=float(g["s"].group(1)),
            rel=float(g["rel"].group(1)) if g["rel"] else float("nan"),
            lead=float(g["lead"].group(1)) if g["lead"] else float("nan"),
            v_lead=float(g["lead"].group(2)) if g["lead"] else float("nan"),
            vmin=float(v[w].min()) if w.any() else float("nan"),
            slow=float(dt[w & (v < 3.0)].sum()) if w.any() else 0.0))
    r["hold_shadow"] = holds
    # 【着手の見送り「速度差不足」・2026-08-27】T3（578101e）で出荷:
    # `rival_speed >= commit_rival_min_mps(5.5)` かつ `v_ego - rival_speed < commit_rel_min_mps(2.0)`
    # が 1.0秒 続いたら着手を見送る。実ログ 70件の正解ラベルで、この帯は **25% しか抜けていない**。
    # ⚠️ 秒（`| 速度差不足 N秒`）は per-tick の累積なので信用してよい。
    #    見送り理由 `速度差不足(rel=.. 相手=..)` は **solve 行（約6.7秒に1行）にしか出ない**ので、
    #    **件数は標本間隔に支配される**（[[measurement_validity_checklist]]）。場所と rel の分布にだけ使う。
    r["rel_block_sec"] = grab(r"速度差不足 ([0-9.]+)秒")
    rel_skips = []
    # ⚠️ `stamped()` は「行頭の [時刻] [node]: の**直後**」しか見ない。見送り理由は
    #    `[mppi] solve ... 見送り[...]` の**行末**に出るので、stamped では拾えない
    #    （注入で確認: 2件入れても 0件と出た）。行ごとに時刻と理由を別々に取る。
    for ln in txt.split("\n"):
        mm = re.search(r"速度差不足\(rel=([-+0-9.]+) 相手=([0-9.]+)\)", ln)
        if not mm:
            continue
        mt = re.search(r"\[(1[0-9]{9}\.[0-9]+)\]", ln)
        if not mt:
            continue
        ts = float(mt.group(1))
        if not in_race(ts):
            continue
        tt = ts - t_bag0
        w = (t >= tt) & (t <= tt + 12.0)
        rel_skips.append(dict(t=tt, rel=float(mm.group(1)), v_rival=float(mm.group(2)),
                              vmin=float(v[w].min()) if w.any() else float("nan"),
                              slow=float(dt[w & (v < 3.0)].sum()) if w.any() else 0.0))
    r["rel_skips"] = rel_skips
    # 【膠着秒・2026-08-25】膠着解消（相手を走路境界にする・rival_bound_m）の主指標。
    # 定義（mcap だけで出す）: v<1.5 かつ 最寄り他車の中心間 <3.0m、脱出エピソード（開始-1s〜終了+2s）の外、
    # 発進のグリッド待ち（t<20s）の外。クラウド run61 の s=169-248 の這い（相手 1.6-1.9m・50秒）がこれ。
    # ⚠️ 戦術層の状態（OVERTAKE）は solve 行が約6.7秒に1行しか出ないので条件に使えない。
    #    代わりに「脱出でない・発進でない・相手が至近・動いていない」で切る。
    esc_mask = np.zeros(len(t), dtype=bool)
    for (ta_, tb_, _n) in episodes:
        esc_mask |= (ego[:, 0] >= ta_ - 1.0) & (ego[:, 0] <= tb_ + 2.0)
    stall = (v < 1.5) & (dmin < 3.0) & (~esc_mask) & (t >= 20.0)
    r["stall_sec"] = float(dt[stall].sum())
    # solve 累積: 境界化 / 楕円解除（rival_bound_m>0 のときだけ出る）
    r["solve_bound"] = grab(r"境界化 ([0-9.]+)秒"); r["solve_bound_skip"] = grab(r"楕円解除([0-9.]+)秒")
    r["solve_wgate"] = grab(r"幅判定差 ([0-9.]+)秒"); r["solve_pgate"] = grab(r"着手判定差 ([0-9.]+)秒")
    r["solve_gate_deny"] = grab(r"統合ゲート 拒否([0-9.]+)秒"); r["solve_gate_start"] = grab(r"発進窓([0-9.]+)秒"); r["solve_gate_open"] = grab(r"開放([0-9.]+)秒")
    # 【影計測の s 帯分解・2026-08-25】solve 行は累積秒しか持たない（約6.7秒に1行）。
    # 連続する solve 行の差分を、その行の時刻の自車弧長 s の 20m 帯に帰属させる（粗いが場所は出る）。
    # ⚠️ 帯の境界をまたぐ 6.7 秒の間の増分は「行の時刻の帯」に落ちる。±1帯の誤差は織り込むこと。
    r["shadow_by_s"] = {}
    for key, pat in (("幅判定差", r"幅判定差 ([0-9.]+)秒"), ("着手判定差", r"着手判定差 ([0-9.]+)秒"),
                     ("幅不足通れた", r"幅不足 通れた([0-9.]+)秒"), ("縦保護", r"縦保護 ([0-9.]+)秒"),
                     ("統合拒否", r"統合ゲート 拒否([0-9.]+)秒"), ("統合開放", r"開放([0-9.]+)秒"),
                     ("接触ピン", None)):
        if pat is None:
            continue
        prev = None; acc = collections.Counter()
        for ts, msg in stamped(r"\[mppi\] solve [^\n]*"):
            m = re.search(pat, msg)
            if not m:
                continue
            val = float(m.group(1))
            if prev is not None and val > prev + 1e-6 and in_race(ts):
                s_here = float(np.interp(ts, ego[:, 0], np.mod(es, L)))
                acc[int(s_here // 20) * 20] += val - prev
            prev = val
        if acc:
            r["shadow_by_s"][key] = acc
    # 【後退相の影ログ・2026-08-25 A/B(REVERSE_ESCALATE)用】
    #   📏影 後退相 終了: 移動 3.80m 起点から 2.15m ヨー +1.23 舵 -0.450 streak=2
    rev_rows = []
    for ts, msg in stamped(r"📏影 後退相 終了[^\n]*"):
        if not in_race(ts):
            continue
        g = lambda pat: (lambda m: float(m.group(1)) if m else None)(re.search(pat, msg))
        rev_rows.append(dict(t=ts - t_bag0, move=g(r"移動 ([0-9.]+)m"), from0=g(r"起点から ([0-9.]+)m"),
                             yaw=g(r"ヨー ([+-]?[0-9.]+)"), steer=g(r"舵 ([+-]?[0-9.]+)"), streak=g(r"streak=([0-9]+)")))
    r["rev_rows"] = rev_rows
    mv = [x["move"] for x in rev_rows if x["move"] is not None]
    r["rev_max"] = max(mv) if mv else None
    r["rev_over3"] = sum(1 for x in mv if x > 3.0 + 1e-6)
    # 各前進相に「直前の後退相の 起点から / streak」を結びつける（時刻で最寄りの直前）
    for f in fwd_rows:
        prev = [x for x in rev_rows if x["t"] <= f["t0"] + 0.3]
        f["rev_from0"] = prev[-1]["from0"] if prev else None
        f["rev_streak"] = prev[-1]["streak"] if prev else None
    return r


_BANDS_G = [(58, 64), (70, 78), (91, 93), (102, 125), (148, 167), (184, 191), (230, 240),
            (264, 272), (276, 284), (288, 293), (309, 317), (326, 332)]


def in_band_global(sv, m=5.0):
    """地図の通れない帯 ±m。analyse() 内の in_band と同じ定義（show から使う）。"""
    return any(a - m <= sv <= b + m for a, b in _BANDS_G)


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
    print("3. 脱出の陽性対照（生きている経路だけ）")
    print(f"{'run':>16} {'🧭打ち切り':>9} {'新抑止':>6} {'旧抑止':>6} {'スタック検知':>10} {'脱出完了':>7} "
          f"{'FWD空振り回':>10} {'同 秒':>6} {'冷却で破棄':>9}")
    for r in rs:
        print(f"{str(r['run']):>16} {r['abort']:9d} {r['suppress_new']:6d} {r['suppress_old']:6d} "
              f"{r['escape']:10d} {r['escape_fin']:7d} {r['fwd_dead']:10d} {r['fwd_dead_sec']:6.1f} {r['cooldown_drop']:9d}")
    print("\n  --- 継続評価（ビルドごとに積む。1本では判定しない）---")
    print(f"  {'run':>16} {'脱出n':>5} {'切返/回':>7} {'v<1最大s':>8} {'v<1合計s':>8} {'🔁空振り切':>9} {'冷却保持':>7} "
          f"{'①抑止 内/外':>11} {'①打切 内/外':>11} {'②保留':>5} {'boost v':>14}")
    for r in rs:
        sw = "—" if r["ep_switch_mean"] is None else f"{r['ep_switch_mean']:.1f}"
        v1m = "—" if r["ep_v1_max"] is None else f"{r['ep_v1_max']:.1f}"
        bf = " ".join(f"{x:.1f}" for x in r["boost_fire"]) or "—"
        print(f"  {str(r['run']):>16} {r['ep_n']:5d} {sw:>7} {v1m:>8} {r['ep_v1_sum']:8.1f} {r['fwd_stall_cut']:9d} {r['cool_keep']:7d} "
              f"{r['sup_in']:5d}/{r['sup_out']:<5d} {r['abt_in']:5d}/{r['abt_out']:<5d} {r['boost_hold']:5d} {bf:>14}")
    print("  ★ 切返/回 が**減っていたら**前科（escape_forward_launch_wait_rejected）の再演＝他が良くても不合格。")
    print("  ①の「外」はレース終了後の発火（run60 の3回はこれ）。判定に使わない。")
    fm = lambda x: "—" if x is None else f"{x:.1f}"
    print(f"\n  {'run':>16} {'膠着秒':>6} | {'床外し':>6} {'幅も不足':>8} {'幅不足通れた':>10} {'通れず':>6} {'並走回避':>8} {'余裕内':>6} {'側反転':>6} {'側選択':>6} {'境界化':>6} {'楕円解除':>8}   （膠着秒は mcap・他は solve 最終行の累積秒）")
    for r in rs:
        print(f"  {str(r['run']):>16} {r['stall_sec']:6.1f} | {fm(r['solve_floor']):>6} {fm(r['solve_floor_w']):>8} {fm(r['solve_wid_ok']):>10} {fm(r['solve_wid_ng']):>6} "
              f"{fm(r['solve_ovl']):>8} {fm(r['solve_ovl_room']):>6} {fm(r['solve_flip']):>6} {fm(r['solve_side']):>6} {fm(r['solve_bound']):>6} {fm(r['solve_bound_skip']):>8}")
    print("  膠着秒 = v<1.5 かつ 最寄り他車<3.0m（脱出とグリッド待ちを除く）。rival_bound の主指標。境界化/楕円解除 は発火の対照。")
    if any(r.get("commit_n") or r.get("deny_n") for r in rs):
        print("\n  --- 着手（🎯・本物）と 拒否（🚫・per-tick）: 帯＝地図の通れない帯 ±5m ---")
        for r in rs:
            cs = " ".join(str(x) for x in r["commit_s"][:20])
            print(f"  {str(r['run']):>16} 着手 {r['commit_n']:3d} うち帯内 {r['commit_band']:3d}   拒否行 {r['deny_n']:4d} うち帯内 {r['deny_band']:4d}"
                  f"({100*r['deny_band']/max(1,r['deny_n']):.0f}%)   着手の s: {cs}")
        print("  ゲートの戻し条件: 40秒地点の悪化 or ラップ1 d3 パス s>65 が2本続いたら OFF。帯内着手が 0 に近づくのが狙い。")
    if any(r.get("rel_block_sec") is not None for r in rs):
        print("\n  --- 着手の見送り「速度差不足」（T3・rel<2.0 かつ 相手>=5.5 が 1.0秒） ---")
        print("  陽性対照: **秒 > 0** かつ **🎯着手が半減（T2 中央 ≒10 → 5 前後）・0 ではない**。")
        print("  ⚠️ 見送り理由の件数は solve 行（約6.7秒に1行）の標本なので**絶対数は使えない**。秒と分布で読む。")
        for r in rs:
            if r.get("rel_block_sec") is None:
                continue
            sk = r.get("rel_skips") or []
            hit = sum(1 for x in sk if x["slow"] >= 2.0)
            print(f"  {str(r['run']):>16} 速度差不足 **{r['rel_block_sec']:.1f}秒**  "
                  f"🎯着手 {r.get('commit_n', 0):3d}  見送り行 {len(sk):3d}"
                  + (f"  うち直後12秒に v<3 が2秒以上 {hit}" if sk else ""))
            for x in sk[:6]:
                print(f"      t={x['t']:6.1f}s rel={x['rel']:+.1f} 相手={x['v_rival']:.1f}m/s "
                      f"→ 直後12秒 v_min {x['vmin']:.1f}  v<3 {x['slow']:.1f}s"
                      + ("  ★見送った先で詰まった" if x["slow"] >= 2.0 else ""))
    if any(r.get("hold_shadow") for r in rs):
        print("\n  --- 継続ゲートの影（🛑影・指令は変えない）: 畳むはずだった場所と、その後12秒 ---")
        print("  ⚠️ 影の回数は**上界**。実際に ON にすると畳んだ後は着手し直すまで評価されないので減る。")
        print("  ★『畳む価値があったか』の代理 = 直後12秒の v<3.0 秒数。0 なら空振り（畳めば待ちを払うだけ）。")
        for r in rs:
            hs = r.get("hold_shadow") or []
            if not hs:
                print(f"  {str(r['run']):>16} 影の発火 **0回**（＝この本では畳む場面が無かった）")
                continue
            hit = sum(1 for h in hs if h["slow"] >= 2.0)
            band = sum(1 for h in hs if in_band_global(h["s"]))
            print(f"  {str(r['run']):>16} 影の発火 {len(hs):3d}回  うち帯内 {band:3d}  "
                  f"うち直後に失点(v<3が2秒以上) **{hit}回** / 空振り {len(hs)-hit}回")
            for h in sorted(hs, key=lambda x: -x["slow"])[:8]:
                print(f"      t={h['t']:6.1f}s s={h['s']:3.0f} rel={h['rel']:+.1f} "
                      f"lead={h['lead']:.1f}m/{h['v_lead']:.1f}m/s → 直後12秒 v_min {h['vmin']:.1f} "
                      f"v<3 {h['slow']:.1f}s {'★失点' if h['slow']>=2.0 else ''}")
    if any(r.get("solve_gate_deny") is not None for r in rs):
        print("\n  --- 統合ゲート（影・指令不変）: 拒否/発進窓/開放 の累積秒 — ★発進窓が大きければ設計やり直し ---")
        for r in rs:
            if r.get("solve_gate_deny") is None: continue
            print(f"  {str(r['run']):>16} 拒否 {r['solve_gate_deny']:.1f}s  うち発進窓 {fm(r['solve_gate_start'])}s  開放 {fm(r['solve_gate_open'])}s")
    if any(r.get("shadow_by_s") for r in rs):
        print("\n  --- 影計測の s 帯分解（solve 行の累積差分を行時刻の s に帰属・±1帯の誤差あり）---")
        print("  ⚠️ 影計測は「到達性の必要条件」であって「代償の予測」ではない（TTC版: 影 発進窓0.9秒 → 実測 40秒地点 −73.2m）。")
        print("     処置が効くと力学が変わり発火は増える＝影の秒は下界。代償は事前登録した結果線でしか測れない。")
        for r in rs:
            for key, acc in r.get("shadow_by_s", {}).items():
                tot = sum(acc.values())
                top = "  ".join(f"s{b}:{v:.1f}" for b, v in sorted(acc.items(), key=lambda x: -x[1])[:6])
                print(f"  {str(r['run']):>16} {key:>8} 計{tot:5.1f}s  {top}")
            if r.get("pin_by_s"):
                tot = sum(r["pin_by_s"].values())
                top = "  ".join(f"s{b}:{v:.1f}" for b, v in r["pin_by_s"].most_common(6))
                print(f"  {str(r['run']):>16} {'1.39ピン':>8} 計{tot:5.1f}s  {top}   （mcap・接触/壁の区別なし）")
    if any(r.get("fwd_rows") for r in rs):
        print("\n  --- 脱出の前進相: ラベル（mcap の符号つき前進量・判定式と独立）と 📏影 の値 ---")
        print(f"  {'run':>16} {'t0':>6} {'相秒':>4} {'前進m':>6} {'直前REV m':>9} {'ラベル':>4} | {'0.8s':>6} {'1.5s':>6} {'2.0s':>6} {'t_z':>5} {'tz+0.7':>6}")
        for r in rs:
            for f in r.get("fwd_rows", []):
                sh = f["shadow"]; g = lambda k: ("%+.2f" % sh[k]) if k in sh else "—"
                pr = "—" if f["prev_rev"] is None else f"{f['prev_rev']:.2f}"
                tz = ("%.2f" % sh["t_z"]) if "t_z" in sh else "—"
                ex = ""
                if f.get("rev_from0") is not None:
                    ex = f"  起点から{f['rev_from0']:.1f}m streak={int(f['rev_streak']) if f.get('rev_streak') is not None else '?'}"
                print(f"  {str(r['run']):>16} {f['t0']:6.1f} {f['dur']:4.1f} {f['prog']:+6.2f} {pr:>9} {f['label']:>4} | "
                      f"{g('0.8s'):>6} {g('1.5s'):>6} {g('2.0s'):>6} {tz:>5} {g('tz+0.7'):>6}{ex}")
        if any(r.get("rev_rows") for r in rs):
            print("\n  --- 後退相（📏影 後退相 終了）: 陽性対照 = 腕B で最大 <=3.0 / 腕A で 3.0 超えが出る ---")
            print(f"  {'run':>16} {'後退n':>5} {'最大m':>6} {'3.0超':>5}   相ごと: 移動m(起点から m, streak)")
            for r in rs:
                rows = r.get("rev_rows", [])
                seq = " ".join(f"{x['move']:.2f}({x['from0']:.1f},{int(x['streak']) if x['streak'] is not None else '?'})"
                               for x in rows if x["move"] is not None)
                mx = "—" if r["rev_max"] is None else f"{r['rev_max']:.2f}"
                print(f"  {str(r['run']):>16} {len(rows):5d} {mx:>6} {r['rev_over3']:5d}   {seq}")
            print("  前進相の行の『直前REV』に加え、起点からの距離が単調に増えていれば「戻りすぎ」仮説の側。")
        allf = [f for r in rs for f in r.get("fwd_rows", [])]
        n_ok = sum(1 for f in allf if f["label"] == "正常"); n_ng = sum(1 for f in allf if f["label"] == "空振り"); n_g = len(allf) - n_ok - n_ng
        print(f"  正常 {n_ok} / 空振り {n_ng} / 灰色 {n_g}（灰色は分離点の計算から外す）。誤発火率<10% を示すには正常が10本以上要る。")
    print("  ①（🧭×前方空き）: BT が要求する**方向**を変える＝生きている。合格は 打ち切り が 0 に近づくこと（脱出相に入らなければ未測定）。")
    print("  ⚠️ 旧版にあった「🧭と🚧が同一秒」「🚧発火の空き」は**影の統計**（🚧は BT 軌道の速度を 0 にするだけで車に届かない）。削除した。")
    print("  FWD空振り = executor が FWD 相を travelled<0.10m で切り替えた回数と、その待ち秒（run53 は 2.5秒で 0.05m）。")
    print("  冷却で破棄 = `still in cooldown; ignoring` の回数（[[giveup_cooldown_is_dead_time]] と同型）。どちらも executor 側の直しの対照。")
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
    print("5. 通過時の実測横分離（車体座標系・中心間。真横=|along|<1.0m ／ 重なり=|along|<2.5m）")
    print(f"{'run':>16} {'真横n':>6} {'真横最小':>8} {'真横p10':>7} {'>=1.30':>7} {'<1.30秒':>7} "
          f"| {'重なりn':>7} {'最小':>5} {'p10':>5} {'<1.30秒':>7} {'最小t':>6} {'s':>4} {'相手':>3} {'判定':>7}")
    for r in rs:
        if r["sep_n"] == 0:
            print(f"{str(r['run']):>16} {0:6d}  並走なし＝未測定")
            continue
        if r["abeam_n"] == 0:
            ab = f"{0:6d} {'—':>8} {'—':>7} {'—':>7} {'—':>7}"
            j = "真横なし"
        else:
            ab = (f"{r['abeam_n']:6d} {r['abeam_min']:8.2f} {r['abeam_p10']:7.2f} "
                  f"{r['abeam_ok_pct']:6.1f}% {r['abeam_bad_sec']:7.1f}")
            j = "✅100%" if r["abeam_ok_pct"] >= 100.0 - 1e-9 else "❌割込"
        print(f"{str(r['run']):>16} {ab} | {r['sep_n']:7d} {r['sep_min']:5.2f} {r['sep_p10']:5.2f} "
              f"{r['sep_bad_sec']:7.1f} {r['sep_min_t']:6.1f} {r['sep_min_s']:4.0f} "
              f"{str(r['sep_min_rival']):>3} {j:>7}")
    # 主1: 並走入口から10秒の進行距離
    print("\n  --- 主1: 並走（|along|<2.5）に入った瞬間から **固定10秒** の進行距離（入口固定・エピソード長で条件づけない）---")
    # ⚠️ 主1 は「真横滞在」と**必ず並べて**読む。相手が減速して走り去った分も進行に入るので、
    #    真横n（滞在）が増えたまま主1 が増えていたら「並走が長引いただけ」（昨夜の LAT145 は真横n 1.3-2.4倍）。
    print(f"  {'run':>16} {'入口n':>5} {'平均m':>7} {'中央m':>7} {'最小m':>7} {'合計m':>8} | "
          f"{'真横n':>6} {'真横秒':>6} {'真横p10':>7} {'真横<1.30秒':>10}   参考: 満速6.9m/s なら 69m")
    for r in rs:
        ab = (f"{r['abeam_n']:6d} {r['abeam_sec']:6.1f} {r['abeam_p10']:7.2f} {r['abeam_bad_sec']:10.1f}"
              if r.get("abeam_n") else f"{0:6d} {'—':>6} {'—':>7} {'—':>10}")
        if r["ov_n"] == 0:
            print(f"  {str(r['run']):>16} {0:5d}  並走なし＝未測定 | {ab}")
            continue
        print(f"  {str(r['run']):>16} {r['ov_n']:5d} {r['ov_prog_mean']:7.1f} {r['ov_prog_med']:7.1f} "
              f"{r['ov_prog_min']:7.1f} {r['ov_prog_sum']:8.1f} | {ab}")
    print("  ⚠️ 主1 が増えても 真横n が増えたままなら「並走が長引いただけ」。主1 は真横n と必ず並べて読む。")
    print("  ⚠️ 窓の終わりが走行終了を超える入口は除外。1.0秒未満の再進入はデバウンス（起点は最初の進入）。")
    print("  ⚠️ 相手が減速して自車がそのまま走り去った場合も「進行」に入る＝抜き切りだけの量ではない。事前登録どおり読むこと。")
    # crash × 横分離
    if any(r.get("crash_x_sep") for r in rs):
        print("\n  --- crash × 横分離（±2秒の最小・1.45 未満なら「近く通した瞬間の接触」）---")
        for r in rs:
            for rt, tc, near, du, nl, na, rv in r.get("crash_x_sep", []):
                if tc is None:
                    tag = "未対応(ピン無し)"
                elif near is None:
                    tag = "重なり無し(相手2.5m以上先)＝追突型・閾値の話ではない"
                elif abs(na) < 1.0:
                    tag = f"真横型 {rv} 横{nl:.2f}m 縦{na:+.2f}m " + ("★1.45未満＝近く通した接触" if nl < 1.45 else "1.45以上")
                else:
                    tag = f"追突型 {rv} 横{nl:.2f}m 縦{na:+.2f}m ＝閾値の話ではない"
                print(f"  {str(r['run']):>16} crash race_t={rt:6.1f} bag_t={tc if tc is None else round(tc,1)} 罰{du:5.1f}s  {tag}")
    print("  合格: >=1.30 が 100%。物理限界 1.30 = 半幅の和。**下げた閾値で「通ったが割った」を捕まえる唯一の量**。")
    print("  定義: 自車の車体座標系で相手を回し、縦 |along|<2.0m のときの横 |lat|（参照線基準は継ぎ目で壊れるので不採用）。")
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
