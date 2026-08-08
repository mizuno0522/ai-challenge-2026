#!/usr/bin/env python3
"""再生した「駐まっている相手」の横を、実際に抜けたかどうかを出す。

なぜ専用に作るのか
------------------
[[log_replay_harness]] のゴーストは AWSIM 上に実体を持たない。こちらが突っ込んでも
止められないので、**「速度が落ちなかった」だけでは抜けた証拠にならない**。
すり抜けていないことを、通過中の中心間距離で確かめる必要がある。

判定:
  通過した   … 相手より前へ出た（弧長 s で追い越した）
  すり抜けた … 通過中の中心間距離が接触幅(1.30m)を下回った瞬間がある
  詰まった   … 前へ出られないまま低速で張り付いた時間

使い方:
    python3 blockade_pass_report.py output/20260808-125250 --rival d2
"""
import argparse
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")
CONTACT_WIDTH_M = 1.30      # vehicle_info: 1.12 + 0.09 + 0.09。中心間がこれを割れば接触
SLOW_MPS = 0.5


def load_line():
    a = np.loadtxt(os.path.join(ENV, "traj_mincurv_t48.csv"), delimiter=",", skiprows=1)
    return a[:, 0], a[:, 1], a[:, 2]


def arc_of(px, py, S, LX, LY):
    j = np.argmin((LX - px) ** 2 + (LY - py) ** 2)
    return S[j]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--rival", default="d2")
    args = ap.parse_args()

    S, LX, LY = load_line()
    L = S[-1]
    bag = None
    for cand in (os.path.join(args.run, "d1", "rosbag2_autoware", "rosbag2_autoware_0.mcap"),
                 os.path.join(args.run, "d1", "rosbag2_autoware.mcap")):
        if os.path.exists(cand):
            bag = cand
    if bag is None:
        import glob
        g = glob.glob(os.path.join(args.run, "**", "*.mcap"), recursive=True)
        bag = g[0] if g else None
    if bag is None:
        print("mcap が見つからない: " + args.run)
        return 1

    from mcap_ros2.reader import read_ros2_messages
    t, x, y, v = [], [], [], []
    for m in read_ros2_messages(bag, topics=["/localization/kinematic_state"]):
        t.append(m.log_time_ns / 1e9)
        p = m.ros_msg.pose.pose.position
        x.append(p.x); y.append(p.y); v.append(m.ros_msg.twist.twist.linear.x)
    t, x, y, v = map(np.array, (t, x, y, v))
    if len(t) < 10:
        print("自車の軌跡が短すぎる"); return 1
    t0 = t[0]; t -= t0

    riv = []
    for m in read_ros2_messages(bag, topics=["/v2x/vehicle_positions"]):
        tt = m.log_time_ns / 1e9 - t0
        for vp in m.ros_msg.vehicles:
            if vp.vehicle_id == args.rival:
                riv.append((tt, vp.position.x, vp.position.y))
    if not riv:
        print(f"{args.rival} が /v2x/vehicle_positions に居ない（再生していない可能性）")
        return 1
    riv = np.array(riv)

    rx = np.interp(t, riv[:, 0], riv[:, 1])
    ry = np.interp(t, riv[:, 0], riv[:, 2])
    inrange = (t >= riv[0, 0]) & (t <= riv[-1, 0])
    d = np.hypot(x - rx, y - ry)

    s_me = np.array([arc_of(a, b, S, LX, LY) for a, b in zip(x, y)])
    s_rv = np.array([arc_of(a, b, S, LX, LY) for a, b in zip(rx, ry)])
    ahead = ((s_me - s_rv + L / 2) % L) - L / 2      # 正なら自車が前

    near = inrange & (d < 8.0)
    print(f"=== {os.path.basename(args.run)} / 相手 {args.rival} ===")
    print(f"自車の走行 {t[-1]:.0f}秒 / 相手が8m以内 {np.diff(t).mean()*near.sum():.0f}秒")
    if not near.any():
        print("相手に8m以内まで近づいていない"); return 0

    dmin = d[near].min()
    print(f"接近中の中心間距離: 最小 {dmin:.2f}m （接触幅 {CONTACT_WIDTH_M:.2f}m）")
    if dmin < CONTACT_WIDTH_M:
        k = np.flatnonzero(near)[np.argmin(d[near])]
        print(f"  ⚠️ すり抜けの疑い: t={t[k]:.1f}s に {dmin:.2f}m まで重なった。"
              f"ゴーストは実体を持たないので、本番なら接触している")
    else:
        print("  ✅ 実体があっても接触しない距離を保っている")

    # 前へ出たか
    behind = near & (ahead < -0.5)
    passed = near & (ahead > 2.0)
    print(f"後方にいた {np.diff(t).mean()*behind.sum():.0f}秒 / 前へ出ていた "
          f"{np.diff(t).mean()*passed.sum():.0f}秒")
    if behind.any() and passed.any():
        first_behind = t[np.flatnonzero(behind)[0]]
        first_pass = t[np.flatnonzero(passed & (t > first_behind))] if (
            passed & (t > first_behind)).any() else []
        if len(first_pass):
            print(f"  ✅ 追い越し成立: t={first_behind:.1f}s に後方 → "
                  f"t={first_pass[0]:.1f}s に前方（{first_pass[0]-first_behind:.1f}秒）")
        else:
            print("  ❌ 後方に着いたあと前へ出ていない")
    elif not passed.any():
        print("  ❌ 一度も前へ出ていない")

    # 詰まった時間
    stuck = near & (v < SLOW_MPS)
    print(f"相手が8m以内で v<{SLOW_MPS}m/s だった時間: "
          f"{np.diff(t).mean()*stuck.sum():.0f}秒")

    # 停止が長かった場所
    if stuck.any():
        b = (s_me[stuck] // 10 * 10).astype(int)
        tot = {}
        dt = np.diff(t).mean()
        for bi in b:
            tot[bi] = tot.get(bi, 0) + dt
        top = sorted(tot.items(), key=lambda kv: -kv[1])[:3]
        print("  場所別: " + " / ".join(f"s={k}-{k+10} {val:.0f}秒" for k, val in top))
    return 0


if __name__ == "__main__":
    sys.exit(main())
