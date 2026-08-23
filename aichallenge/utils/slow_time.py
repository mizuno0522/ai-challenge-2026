#!/usr/bin/env python3
"""**v<4m/s の秒/周** を測る。複数チーム10走行で 秒/周 と r=+0.911（R²=0.83）。

⚠️ 主指標をここへ移す理由（ピアの複数チーム分析・2026-08-23）:
    秒/周 と v<4 の秒/周   r=**+0.911** p=0.0002
    秒/周 と 罰速帯        r=+0.762    p=0.010
    秒/周 と **壁接触**     r=**-0.293** p=0.41  ← **無関係・符号すら逆**
  決定的な反証: shibuya は壁接触18件・罰0秒で **52.4秒/周（全体2位）**。
＝ **壁接触・隅p10 を主指標にしてはいけない。** 周回時間を決めているのは遅い時間。
"""
import argparse
import os

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    print(f"  {'走行':<16}{'枠':<4}{'制御器':<6}{'周':>3}{'v<4 秒/周':>11}{'停止秒/周':>10}"
          f"{'罰速帯秒/周':>12}{'v>6 秒/周':>11}")
    for run in a.runs:
        run = run.rstrip("/")
        import json
        try:
            summ = json.load(open(f"{run}/result-summary.json"))
        except Exception:
            continue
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
            v0 = [x for x in summ["vehicles"] if x["vehicle_number"] == p]
            laps = v0[0]["lap_count"] if v0 else 0
            if laps < 1:
                continue
            T, V = [], []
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
            if len(T) < 50:
                continue
            T = np.array(T)
            V = np.array(V)
            dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
            f4 = dt[V < 4.0].sum() / laps
            f0 = dt[V < 0.5].sum() / laps
            fp = dt[(V >= 1.30) & (V <= 1.50)].sum() / laps
            f6 = dt[V > 6.0].sum() / laps
            print(f"  {os.path.basename(run):<16}P{p:<3}{who:<6}{laps:3d}{f4:11.1f}{f0:10.1f}"
                  f"{fp:12.1f}{f6:11.1f}")
    print("\n  ⚠️ 主指標は **v<4 秒/周**。壁接触・隅p10 は周回時間と無関係（r=-0.29）。")


if __name__ == "__main__":
    main()
