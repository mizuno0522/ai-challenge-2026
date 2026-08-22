#!/usr/bin/env python3
"""舵指令の「ガタつき」を MPC と MPPI で比べる。

なぜ（2026-08-22 深夜・利用者の観察）
「MPPI は MPC よりふらついている。平滑化を入れたほうがいいかも」。
コードを読むと構造的な差が実在する:

    MPC   `steer_low_pass_gain` / `accel_low_pass_gain` ＝ **tick 間の出力にローパス**
    MPPI  該当なし（grep 0件）。持っている `smooth_window=5` は
          **予測ホライゾンに沿った平滑**（1つの計画の中を均す）で、tick 間は均さない。
          毎tick K=256本を新しいノイズで再サンプルするので加重平均が tick ごとに跳びうる。

⚠️ ただし**実測せずに足さない**。ローパスは位相遅れを生み、今日測った
「MPPI の追従の良さ（実現率 0.983・横 p90 0.52m）」を悪化させうる。
遅れはアクチュエータの τ=0.25s と**直列**に効くので、コーナーで膨らむ側に倒れかねない。

測る量: `/control/command/control_cmd` の steering_tire_angle の **tick 間差分**。
⚠️ このトピックは schema encoding が ros2idl で mcap_ros2 がデコードできないので
   CDR を直接読む（offset 20）。既存 utils がこれを読んでいないのはこのため。

使い方: python3 steer_roughness.py <run_dir> [run_dir ...]
"""
import argparse
import math
import os
import struct

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def load(d):
    bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    if not os.path.exists(bag):
        return None, None
    C, V = [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = None
        for sch, ch, m in rd.iter_messages(
                topics=["/control/command/control_cmd", "/localization/kinematic_state"]):
            t = m.log_time * 1e-9
            if ch.topic.endswith("control_cmd"):
                if len(m.data) >= 24:
                    C.append((t, struct.unpack_from("<f", m.data, 20)[0]))
            else:
                if dec is None:
                    dec = DecoderFactory().decoder_for("cdr", sch)
                o = dec(m.data)
                V.append((t, o.twist.twist.linear.x))
    return (np.array(C) if C else None), (np.array(V) if V else None)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    print(f"  {'走行':<16}{'枠':<4}{'制御器':<6}{'n':>7}{'|Δδ| 中央':>11}{'p90':>8}{'p99':>8}"
          f"{'>0.05rad':>10}{'v中央':>7}")
    agg = {}
    for run in a.runs:
        run = run.rstrip("/")
        for p in (1, 2, 3):
            d = f"{run}/d{p}"; lg = f"{d}/autoware.log"
            if not os.path.isdir(d) or not os.path.exists(lg):
                continue
            t = open(lg, errors="ignore").read(3_000_000)
            who = "MPPI" if "mppi_controller" in t else (
                  "MPC" if "[mpc_controller" in t else "ghost")
            if who == "ghost":
                continue
            C, V = load(d)
            if C is None or len(C) < 50:
                continue
            # ⚠️ 停止中は舵が動かないので**走っている tick だけ**で測る（母集団を揃える）
            v = np.interp(C[:, 0], V[:, 0], V[:, 1]) if V is not None else np.ones(len(C)) * 9
            dd = np.abs(np.diff(C[:, 1]))
            vm = v[1:] > 3.0
            if vm.sum() < 50:
                continue
            dd = dd[vm]
            print(f"  {os.path.basename(run):<16}P{p:<3}{who:<6}{len(dd):7d}"
                  f"{np.median(dd):11.4f}{np.percentile(dd,90):8.4f}"
                  f"{np.percentile(dd,99):8.4f}{100*np.mean(dd>0.05):9.1f}%"
                  f"{np.median(v[1:][vm]):7.2f}")
            agg.setdefault(who, []).append(dd)
    print()
    for k in ("MPC", "MPPI"):
        if k not in agg:
            continue
        d = np.concatenate(agg[k])
        print(f"  ** {k:5s} n={len(d):6d}  |Δδ| 中央 {np.median(d):.4f}  "
              f"p90 {np.percentile(d,90):.4f}  p99 {np.percentile(d,99):.4f}  "
              f">0.05rad {100*np.mean(d>0.05):.1f}%")
    if "MPC" in agg and "MPPI" in agg:
        a1, a2 = np.concatenate(agg["MPC"]), np.concatenate(agg["MPPI"])
        r = np.median(a2) / max(np.median(a1), 1e-9)
        print(f"\n  → MPPI / MPC の |Δδ| 中央の比 = **{r:.2f}倍**")
        print("  ⚠️ 1.0 付近なら「ふらつき」は舵指令の高周波では説明できない。"
              "その場合は経路そのもの（横位置の振動）を見ること。")


if __name__ == "__main__":
    main()
