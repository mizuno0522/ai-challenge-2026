#!/usr/bin/env python3
"""v<4 秒/周 を **発進40秒** と **定常** に割る。

なぜ（2026-08-23 ピアの訂正と依頼）
ピアは当初「残り差のほぼ全額が発進」としたが**撤回**した。
`秒/周` が既に周回数で正規化しているぶんを二重計上していたため。正しい帰属:
    **発進 +2.2 秒/周 ／ 定常 +6.4 秒/周**  ＝ **定常のほうが大きい**
（発進はコストが毎回4秒/周前後で一定なので目立っただけ）

そして `side_swap_respects_rival`（側の入れ替えを相手側へ行かせない）は
**発進のグリッドでしか効かないはず**。＝ **定常側が動いていたらそれは①の効果ではない**
（別の交絡）という**陰性対照**になる。

⚠️ 接触系（crash件数）は判定に使わない。過分散比2.8で、実測σだと1群46本必要。
   n=4 の 14.7 対 6.4 は容易に偶然の範囲（ピアの指摘。こちらが見出しに置いたのは誤り）。

使い方: python3 start_steady.py <run_dir> [run_dir ...]
"""
import argparse
import json
import os

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--start", type=float, default=40.0, help="発進とみなす秒数")
    a = ap.parse_args()
    print(f"  {'走行':<16}{'制御器':<6}{'周':>3}{'v<4 総':>8}{'発進':>7}{'定常':>7}"
          f"{'40s距離':>9}{'v>6到達':>9}{'1.39帯':>8}{'最長':>8}{'総秒':>8}")
    for run in a.runs:
        run = run.rstrip("/")
        try:
            summ = json.load(open(f"{run}/result-summary.json"))
        except Exception:
            continue
        for p in (1, 2, 3):
            d, lg = f"{run}/d{p}", f"{run}/d{p}/autoware.log"
            bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
            if not os.path.exists(lg) or not os.path.exists(bag):
                continue
            t0 = open(lg, errors="ignore").read(3_000_000)
            who = "MPPI" if "mppi_controller" in t0 else (
                  "MPC" if "[mpc_controller" in t0 else "ghost")
            if who == "ghost":
                continue
            v0 = [x for x in summ["vehicles"] if x["vehicle_number"] == p]
            if not v0 or v0[0]["lap_count"] < 1:
                continue
            laps = v0[0]["lap_count"]
            T, V, P = [], [], []
            with open(bag, "rb") as f:
                rd = make_reader(f, decoder_factories=[DecoderFactory()])
                dec = None
                for sch, ch, m in rd.iter_messages(
                        topics=["/localization/kinematic_state"]):
                    if dec is None:
                        dec = DecoderFactory().decoder_for("cdr", sch)
                    o = dec(m.data)
                    T.append(m.log_time * 1e-9)
                    V.append(o.twist.twist.linear.x)
                    P.append((o.pose.pose.position.x, o.pose.pose.position.y))
            if len(T) < 100:
                continue
            T = np.array(T) - T[0]
            V = np.array(V)
            dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
            st = T <= a.start
            slow = V < 4.0
            # 走行距離（発進 start 秒時点まで）
            dist = 0.0
            for k in range(1, len(T)):
                if T[k] > a.start:
                    break
                dist += ((P[k][0] - P[k-1][0]) ** 2 + (P[k][1] - P[k-1][1]) ** 2) ** 0.5
            # v<4 が1秒以上続く連続エピソードの**最長秒**（件数でなく最長・ピアの提案）
            longest=0.0; run_t=0.0
            for k in range(len(T)):
                if V[k]<4.0: run_t+=dt[k]
                else:
                    if run_t>longest: longest=run_t
                    run_t=0.0
            longest=max(longest,run_t)
            i6 = np.where(V > 6.0)[0]
            t6 = T[i6[0]] if len(i6) else float("nan")
            pen = dt[st & (V >= 1.30) & (V <= 1.50)].sum()
            print(f"  {os.path.basename(run):<16}{who:<6}{laps:3d}"
                  f"{dt[slow].sum()/laps:8.1f}{dt[st & slow].sum()/laps:7.1f}"
                  f"{dt[~st & slow].sum()/laps:7.1f}{dist:9.1f}{t6:9.1f}{pen:8.1f}"
                  f"{longest:8.1f}{v0[0]['total_lap_time']:8.1f}")
    print(f"\n  ⚠️ 側の入れ替え禁止は**発進にしか効かないはず**。"
          f"定常側が動いていたら別の交絡（陰性対照）。")


if __name__ == "__main__":
    main()
