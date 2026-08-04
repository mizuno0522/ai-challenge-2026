#!/usr/bin/env python3
"""実際に「抜けた回数」と、追い越し予定地点の選ばれ方を出す。

なぜ要るのか
------------
追い越しの良し悪しを「着手できたか」「実現率」で見てきたが、どれも最後まで
繋がらなかった。2026-08-04 のレース26では追い越しモードに 285秒 いて、
実際に順位が入れ替わったのは **1回だけ**（T6）。抜けた回数を直接数える。

使い方:
    python3 pass_count.py <run_dir> [<run_dir> ...]
"""
import glob
import os
import pickle
import re
import sys
from collections import Counter

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import course_map as cm  # noqa: E402

S, X, Y, PSI, K = cm.load_line()
CORNERS, KS = cm.find_corners(S, K)


def cname(s_):
    for n, (a, b) in enumerate(CORNERS, 1):
        if S[a] <= s_ <= S[b]:
            return f"T{n}"
    return "直線部"


def cumulative(xs, ys):
    """周回込みの累積進行距離。"""
    s = np.array([S[int(np.argmin((X - a) ** 2 + (Y - b) ** 2))] for a, b in zip(xs, ys)])
    lap = np.r_[0, np.cumsum((np.diff(s) < -100).astype(int))]
    return s + lap * S[-1], s


def load(run):
    f = sorted(glob.glob(f"{run}/d1/rosbag2_autoware/*.mcap"))
    if not f:
        return None
    from mcap_ros2.reader import read_ros2_messages
    t, x, y, v, V = [], [], [], [], {}
    for m in read_ros2_messages(f[0], topics=["/localization/kinematic_state",
                                              "/v2x/vehicle_positions"]):
        tt = m.log_time_ns / 1e9
        if m.channel.topic.endswith("kinematic_state"):
            p = m.ros_msg.pose.pose.position
            t.append(tt), x.append(p.x), y.append(p.y)
            v.append(m.ros_msg.twist.twist.linear.x)
        else:
            for veh in m.ros_msg.vehicles:
                V.setdefault(veh.vehicle_id, []).append((tt, veh.position.x, veh.position.y))
    return np.array(t), np.array(x), np.array(y), np.array(v), V


def passes(tg, cg, tr, cr):
    """順位入れ替えの時刻と向き。前後15秒で符号が安定しているものだけ数える。"""
    ci = np.interp(tr, tg, cg)
    diff = cr - ci                      # 正なら相手が前
    out, last = [], -1e9
    for k in np.where(np.diff(np.sign(diff)) != 0)[0]:
        tt = tr[k]
        before = diff[(tr > tt - 15) & (tr < tt - 2)]
        after = diff[(tr > tt + 2) & (tr < tt + 15)]
        if len(before) > 5 and len(after) > 5 and \
                np.sign(np.median(before)) != np.sign(np.median(after)) and tt - last > 20:
            out.append((tt, "抜いた" if np.median(after) < 0 else "抜かれた"))
            last = tt
    return out


def main():
    for run in sys.argv[1:]:
        run = run.rstrip("/")
        d = load(run)
        if d is None:
            print(f"{run}: mcap が無い")
            continue
        t, x, y, v, V = d
        cg, sg = cumulative(x, y)
        tg = t - t[0]
        print(f"\n=== {os.path.basename(run)} ===")
        print(f"自車の総進行 {cg[-1]-cg[0]:.0f} m")
        for vid, arr in sorted(V.items()):
            a = np.array(arr)
            cr, _ = cumulative(a[:, 1], a[:, 2])
            tr = a[:, 0] - t[0]
            ev = passes(tg, cg, tr, cr)
            n_ok = sum(1 for _, k in ev if k == "抜いた")
            print(f"  {vid}: 総進行 {cr[-1]-cr[0]:6.0f} m  "
                  f"抜いた {n_ok} 回 / 抜かれた {len(ev)-n_ok} 回")
            for tt, k in ev:
                i = int(np.clip(np.searchsorted(tg, tt), 0, len(tg) - 1))
                print(f"      {tt:6.1f}s {k} @{cname(sg[i])} (s={sg[i]:.0f})")

        log = f"{run}/d1/autoware.log"
        if os.path.exists(log):
            c = Counter()
            for ln in open(log, errors="ignore"):
                m = re.search(r"追い越し予定地点 s=(\d+)m", ln)
                if m:
                    c[int(m.group(1))] += 1
            if c:
                print("  追い越し予定地点（上位5）:")
                for s_, n in c.most_common(5):
                    print(f"      s={s_:3d} ({cname(s_):>5s}) {n:4d} 回")


if __name__ == "__main__":
    main()
