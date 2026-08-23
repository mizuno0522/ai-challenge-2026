#!/usr/bin/env python3
"""0.5-2.0 m/s の「這い」の中身を分解する。**実装の前に測る。**

なぜ（2026-08-23 利用者の指摘）
「微妙に進むからスタック検知できないのかな」——コードはそのとおりだった:
    condition_nodes.cpp:774  `else if (ego_speed < stuck_speed_threshold)`  ← **0.3 m/s**
    → 0.35m/s でじりじり進むと `low_speed_elapsed_` がリセットされ**永久に検知されない**
    → **進んだ距離は一切見ていない**
帯別の実測（確認走行6戦・MPPI）:
    検知される帯 (<0.5)     **3.3秒/周**
    検知されない帯 (0.5-2)  **10.4秒/周**   ← 3倍
＝ 脱出機構は失点の小さいほうしか見ていない。

⚠️ ただし「遅い」と「詰まっている」は別。**弧長が進んでいれば詰まりではない**
（コーナーの正常な低速・追従待ち）。処置を決める前にそこを分ける:

    ① 弧長の前進が **5秒で3m未満** の割合  → 高ければ本物の詰まり（距離ベース検知が効く）
    ② そのとき相手が **3m以内** の割合      → 押し合いか、単なる追従待ちか

使い方: python3 crawl_anatomy.py <run_dir> [run_dir ...]
"""
import argparse
import math
import os

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

PKG = ("/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/"
       "multi_purpose_mpc_ros")
CSV = PKG + "/env/final_ver3/traj_mincurv_t48.csv"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--win", type=float, default=5.0, help="前進を見る窓[s]")
    ap.add_argument("--minmove", type=float, default=3.0, help="この距離未満なら詰まり[m]")
    a = ap.parse_args()
    ref = np.loadtxt(CSV, delimiter=",", skiprows=1)
    s, rx, ry = ref[:, 0], ref[:, 1], ref[:, 2]
    tot = float(s[-1])

    print(f"  {'走行':<16}{'制御器':<6}{'這い秒':>8}{'詰まり%':>9}{'相手至近%':>11}"
          f"{'両方%':>8}")
    for run in a.runs:
        run = run.rstrip("/")
        for p in (1, 2, 3):
            d = f"{run}/d{p}"
            lg = f"{d}/autoware.log"
            bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
            if not os.path.exists(lg) or not os.path.exists(bag):
                continue
            t0 = open(lg, errors="ignore").read(3_000_000)
            who = "MPPI" if "mppi_controller" in t0 else (
                  "MPC" if "[mpc_controller" in t0 else "ghost")
            if who == "ghost":
                continue
            T, V, P, RV = [], [], [], []
            with open(bag, "rb") as f:
                rd = make_reader(f, decoder_factories=[DecoderFactory()])
                dec = {}
                for sch, ch, m in rd.iter_messages(
                        topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
                    if sch.name not in dec:
                        dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
                    o = dec[sch.name](m.data)
                    if ch.topic.endswith("kinematic_state"):
                        T.append(m.log_time * 1e-9)
                        V.append(o.twist.twist.linear.x)
                        P.append((o.pose.pose.position.x, o.pose.pose.position.y))
                    else:
                        RV.append((m.log_time * 1e-9,
                                   [(x.position.x, x.position.y) for x in o.vehicles]))
            if len(T) < 200:
                continue
            T = np.array(T)
            V = np.array(V)
            dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
            arc = np.array([float(s[int(np.argmin((rx - x) ** 2 + (ry - y) ** 2))])
                            for x, y in P])
            rt = np.array([x[0] for x in RV]) if RV else np.array([])
            crawl = (V >= 0.5) & (V < 2.0)
            tot_c = dt[crawl].sum()
            if tot_c < 1.0:
                continue
            stuck_t = near_t = both_t = 0.0
            for k in np.where(crawl)[0]:
                # 窓 win 秒での弧長の前進（折り返しを畳む）
                j = int(np.searchsorted(T, T[k] - a.win))
                if j < 0:
                    j = 0
                adv = (arc[k] - arc[j] + tot / 2) % tot - tot / 2
                is_stuck = (T[k] - T[j] >= a.win * 0.8) and (adv < a.minmove)
                is_near = False
                if len(rt):
                    q = int(np.argmin(np.abs(rt - T[k])))
                    if abs(rt[q] - T[k]) < 0.5 and RV[q][1]:
                        is_near = min(math.hypot(ox - P[k][0], oy - P[k][1])
                                      for ox, oy in RV[q][1]) <= 3.0
                if is_stuck:
                    stuck_t += dt[k]
                if is_near:
                    near_t += dt[k]
                if is_stuck and is_near:
                    both_t += dt[k]
            print(f"  {os.path.basename(run):<16}{who:<6}{tot_c:8.1f}"
                  f"{100*stuck_t/tot_c:8.0f}%{100*near_t/tot_c:10.0f}%{100*both_t/tot_c:7.0f}%")
    print(f"\n  詰まり% = 直近{a.win:.0f}秒の弧長前進が {a.minmove:.0f}m 未満")
    print("  ⚠️ 詰まり%が低ければ「遅いが進んでいる」＝脱出の話ではない。閾値を触ってはいけない。")


if __name__ == "__main__":
    main()
