#!/usr/bin/env python3
"""overtake-ab 1走ぶんの合否を1画面で出す。

使い方:
    python3 aichallenge/utils/overtake_ab_report.py output/20260731-230725

【合格条件・2026-07-31】この順で見る。上が満たされないなら下は読む意味が無い。
  0. 制御周期 >= 30Hz          … 割ったら結果は無効（CPU不足が壁ペナルティを捏造する）
  1. 接触ペナルティ 0 件        … 提出の必須条件
  2. 実クリアランス >= 1.45m 率 … 追い越しが成立しうるか（1.45m = 両車の半幅の和）
  3. 6周合計                    … 参考。1走ずつの比較で数秒差は分離できない

接触の判定は「速度が 1.39m/s に張り付く」エピソード。AWSIM は接触後 10 秒
そこへクランプする。1.5s 未満は通常の低速走行と区別できないので数えない。
詳細は [[cloud-vs-local-race-env-20260730]]。
"""
import pathlib
import re
import sys

import numpy as np

CLAMP_V = 1.39
CLAMP_TOL = 0.03
MIN_CLAMP_SEC = 1.5
MIN_HEALTHY_HZ = 30.0
NEED_CLEARANCE_M = 1.45


ENV = pathlib.Path(__file__).resolve().parents[1] / (
    "workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")
# 車体の外接円半径[m]（= MPC の bicycle_model.safety_margin）。占有格子の距離変換が
# この値を下回った瞬間、車体のどこかが壁の内側に入っている。
VEHICLE_RADIUS_M = 0.906


def read_bag(path):
    """control_cmd は ros2idl のため mcap_ros2 が復号できない → CDR を直接読む。"""
    import struct

    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    ego, cmd = [], []
    fac, dec = DecoderFactory(), {}
    with open(path, "rb") as f:
        for sc, ch, rec in make_reader(f, decoder_factories=[fac]).iter_messages(
                topics=["/localization/kinematic_state",
                        "/control/command/control_cmd"]):
            t = rec.log_time / 1e9
            if ch.topic == "/control/command/control_cmd":
                # 4B encapsulation + stamp(8) + lateral{stamp(8),steer,rate}
                #                            + longitudinal{stamp(8), speed, ...}
                cmd.append((t, struct.unpack_from("<f", rec.data, 36)[0]))
                continue
            if sc.id not in dec:
                dec[sc.id] = fac.decoder_for("cdr", sc)
            r = dec[sc.id](rec.data)
            p = r.pose.pose.position
            ego.append((t, r.twist.twist.linear.x, p.x, p.y))
    return np.array(ego), np.array(cmd)


def wall_clearance(ego):
    """走行中の壁までの距離[m]の分布。占有格子の距離変換で測る。

    接触0件でも「たまたま当たらなかっただけ」か「余裕を持って走れている」かは
    別問題なので、ペナルティ件数とは独立にこれを見る。
    """
    try:
        from PIL import Image
        from scipy.ndimage import distance_transform_edt
    except ImportError:
        return None
    yaml = (ENV / "occupancy_grid_map.yaml").read_text()
    org = [float(v) for v in re.findall(r"^- ([-\d.]+)", yaml, re.M)]
    res = float(re.search(r"resolution: ([\d.]+)", yaml).group(1))
    img = np.array(Image.open(ENV / "occupancy_grid_map.pgm"))
    dist = distance_transform_edt(~(img < 100)) * res
    h, w = dist.shape
    col = ((ego[:, 2] - org[0]) / res).astype(int)
    row = (h - 1 - (ego[:, 3] - org[1]) / res).astype(int)
    ok = (row >= 0) & (row < h) & (col >= 0) & (col < w)
    return dist[row[ok], col[ok]]


def escape_windows(log, t_bag0):
    """スタック脱出（後退）が出ていた時刻の区間を返す。

    【なぜ要るか・2026-07-31】AWSIM は後退速度を 1.39m/s に固定し、しかも後退を
    *正の速度* として報告する。接触ペナルティのクランプ値とまったく同じ波形になり、
    速度だけでは区別できない。実測(run 20260731-232249)ではスタック脱出192回の走行を
    「接触8件」と誤検出した。ログの脱出メッセージが出ている区間は判定から除外する。
    """
    ts = [float(m) for m in re.findall(
        r"\[(\d{10}\.\d+)\].*(?:スタック脱出|Reverse escape)", log)]
    if not ts:
        return []
    ts.sort()
    out, start, prev = [], ts[0], ts[0]
    for x in ts[1:]:
        if x - prev > 2.0:
            out.append((start - t_bag0 - 1.0, prev - t_bag0 + 3.0))
            start = x
        prev = x
    out.append((start - t_bag0 - 1.0, prev - t_bag0 + 3.0))
    return out


def clamp_episodes(t, v, cmd):
    """接触ペナルティ（速度が 1.39m/s に固定される）だけを取り出す。

    【速度だけでは判定できない・2026-07-31】1.39m/s に一致する状態は3つある:
      (a) 接触ペナルティのクランプ … 指令は速いのに実速度が固定される（これが目的）
      (b) スタック脱出の後退       … AWSIM は後退を 1.39m/s・正の値で報告する
      (c) 低速でもがいている車     … 0.3-1.4m/s を往復する途中で 1.39 を通過する
    (b) は呼び出し側がログの脱出時刻で除外する。(c) をここで落とすため、
      ・指令速度が 1.39 より十分速いこと（＝出したいのに出せていない）
      ・区間内の実速度がほぼ一定であること（＝もがきではなく固定されている）
    の2つを要求する。実測 run 20260731-234927 では (c) を10件も接触と誤検出しており、
    その全件で接触直前の速度が 0.3-1.4m/s、最寄りの他車は 7-55m 離れていた。
    """
    idx = np.flatnonzero(np.abs(v - CLAMP_V) < CLAMP_TOL)
    if len(idx) == 0:
        return []
    groups, cur = [], [idx[0]]
    for a, b in zip(idx, idx[1:]):
        if t[b] - t[a] <= 0.4:
            cur.append(b)
        else:
            groups.append(cur)
            cur = [b]
    groups.append(cur)

    ct, cv = cmd[:, 0], cmd[:, 1]
    out = []
    for g in groups:
        i, j = g[0], g[-1]
        dur = t[j] - t[i]
        if dur < MIN_CLAMP_SEC:
            continue
        seg = v[i:j + 1]
        if seg.std() > 0.02:               # もがいている（固定されていない）
            continue
        cm = cv[(ct >= t[i]) & (ct <= t[j])]
        if len(cm) == 0 or np.median(cm) < 2.5:   # 自分から遅く走っているだけ
            continue
        out.append((t[i] - t[0], dur))
    return out


def main(run_dir):
    run = pathlib.Path(run_dir)
    d1 = run / "d1"
    log = (d1 / "autoware.log").read_text(errors="ignore")
    bags = sorted((d1 / "rosbag2_autoware").glob("*.mcap"))
    if not bags:
        sys.exit(f"no mcap under {d1}/rosbag2_autoware")

    ego, cmd = read_bag(bags[0])
    t, v = ego[:, 0], ego[:, 1]
    wall = wall_clearance(ego)
    dt = np.diff(cmd[:, 0])
    dt = dt[(dt > 0) & (dt < 2)]
    hz = len(cmd) / (cmd[-1, 0] - cmd[0, 0])

    # 【公式判定があるならそれを使う・2026-07-31】走行が最後まで回ると
    # <run>/d1-result-details.json に penalty_by_kind (crash/wall/over) が書かれる。
    # 速度波形からの推定は件数こそ近いが *種別を外す*。実測 run 20260731-234927 では
    # 推定10件を「車との接触」寄りに読んだが、公式は 12件すべて wall・crash 0件だった。
    # 種別を外すと対策の方向を丸ごと間違えるので、あるときは必ず公式を優先する。
    official = None
    for cand in (run / "d1-result-details.json", d1 / "d1-result-details.json"):
        if cand.exists():
            import json
            official = json.loads(cand.read_text())
            break

    laps = [float(m) for m in re.findall(r"Lap \d completed! Lap time: ([\d.]+)", log)]
    esc = escape_windows(log, t[0])
    n_esc = len(re.findall(r"スタック脱出", log))
    eps_all = clamp_episodes(t, v, cmd)
    eps = [e for e in eps_all
           if not any(a <= e[0] <= b for a, b in esc)]
    masked = len(eps_all) - len(eps)
    clear = np.array([float(m) for m in
                      re.findall(r"TRUE_rival_clearance=([\d.]+)m", log)])
    offs = np.array([abs(float(m)) for m in
                     re.findall(r"Overtaking\. offset [-\d.]+/([-\d.]+)m", log)])

    # 【オフセット実現率・2026-08-01】MPC が横オフセットを実際に走ったかを直接測る。
    # 指令(コリドー丸め後の applied)に対し車が参照線からどれだけ横に出たか。
    # e_y_center_blend=1.0（旧挙動）では xr[e_y] が壁の中点＝指令 L が代数的に相殺され、
    # 実測でこの比は 0.06・相関 -0.26 だった（run 20260729-233833）。0.0 に直すと
    # 1.0 に近づくはずで、これが P0 の合否そのもの。|指令| > 0.5m の tick だけ見る。
    pairs = [(float(a), float(b)) for a, b in re.findall(
        r"Overtaking\. offset ([-\d.]+)/[-\d.]+m \(ego_lat_from_base=([-\d.]+)m", log)]
    ratio = np.array([b / a for a, b in pairs if abs(a) > 0.5])

    ok_rate = hz >= MIN_HEALTHY_HZ
    if official is not None:
        n_pen = official["penalty_count"]
        kinds = official["penalty_by_kind"]
        pen_txt = (f"{n_pen} 件 {official['penalty_total_seconds']:.1f}s "
                   f"[公式] crash={kinds['crash']['count']} "
                   f"wall={kinds['wall']['count']} over={kinds['over']['count']}")
    else:
        n_pen = len(eps)
        pen_txt = (f"{n_pen} 件 [波形からの推定・種別は不明]"
                   + (f"  {[(round(a, 1), round(b, 1)) for a, b in eps]}" if eps else ""))
    ok_pen = n_pen == 0
    print(f"=== {run.name} ===")
    print(f"{'[OK]' if ok_rate else '[NG]'} 制御周期 {hz:.1f} Hz "
          f"(p95={np.percentile(dt, 95) * 1e3:.0f}ms, dt>50ms={100 * np.mean(dt > 0.05):.1f}%)")
    if not ok_rate:
        print("     -> 30Hz未満。この走行の結果は A/B に使ってはいけない。")
    print(f"{'[OK]' if ok_pen else '[NG]'} ペナルティ {pen_txt}")
    if n_esc:
        print(f"{'[NG]':>4} スタック脱出 {n_esc} tick "
              f"(後退は 1.39m/s で報告されるためクランプ {masked} 件を除外)")
    if len(clear):
        print(f"     追い越し {len(clear)} tick, 実クリアランス>={NEED_CLEARANCE_M}m は "
              f"{100 * np.mean(clear >= NEED_CLEARANCE_M):.0f}% "
              f"(中央値{np.median(clear):.2f}m, 最大{clear.max():.2f}m)")
        print(f"     コリドー丸め後の目標オフセット 中央値{np.median(offs):.2f}m "
              f"最大{offs.max():.2f}m")
    if len(ratio):
        med = float(np.median(ratio))
        print(f"{'[OK]' if med >= 0.5 else '[NG]'} オフセット実現率 中央値{med:+.2f} "
              f"(n={len(ratio)}, 旧挙動の実測は +0.06)")
    else:
        print("     追い越しの実行 tick は 0")
    # 【QP緩和は構造的な無理のサイン・2026-08-01】bt_navigator が横へずらした軌道を
    # MPC が安全マージンを削らないと追従できない状態。上位チームのログ(autoware(10))は
    # 0回、私たちは26回(うち13回が段階4/5、緩和量最大0.72m)だった。オフセットを
    # 大きくする変更はこれを増やす方向なので、必ず一緒に見ること。
    n_relax = len(re.findall(r"Relaxed safety margin", log))
    deep = len(re.findall(r"Relaxed safety margin by [\d.]+ \(4/5\)", log))
    if n_relax:
        print(f"{'[NG]' if deep else '    '} QP安全マージン緩和 {n_relax} 回"
              f"（段階4/5が {deep} 回）")

    if wall is not None and len(wall):
        touch = 100 * np.mean(wall < VEHICLE_RADIUS_M)
        print(f"{'[OK]' if touch < 0.5 else '[NG]'} 壁までの距離 "
              f"最小{wall.min():.2f}m p1={np.percentile(wall, 1):.2f}m "
              f"中央値{np.median(wall):.2f}m  "
              f"車体半径{VEHICLE_RADIUS_M}mを下回った時間={touch:.2f}%")
    if laps:
        print(f"     ラップ {[round(x, 2) for x in laps]}  合計 {sum(laps):.2f}s")

    # 合否。制御周期が足りない走行は判定不能（PASS にも FAIL にもしない）。
    ok_wall = wall is None or not len(wall) or np.mean(
        wall < VEHICLE_RADIUS_M) * 100 < 0.5
    ok_stuck = n_esc == 0
    if not ok_rate:
        verdict = "INVALID (制御周期不足。CPU を空けて取り直すこと)"
        code = 2
    elif ok_pen and ok_wall and ok_stuck:
        verdict = "PASS"
        code = 0
    else:
        ng = []
        if not ok_pen:
            ng.append(f"ペナルティ{n_pen}件")
        if not ok_wall:
            ng.append("壁の内側")
        if not ok_stuck:
            ng.append(f"スタック{n_esc}tick")
        verdict = "FAIL (" + ", ".join(ng) + ")"
        code = 1
    print(f"==> {verdict}")
    return code


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "output/latest") or 0)
