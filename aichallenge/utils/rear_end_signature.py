#!/usr/bin/env python3
"""追突の署名を既存の bag から後付けで抽出する（走り直し不要）。

なぜ（2026-08-23・ピアの分析を受けて）
run31 の罰速帯25秒のうち **18.7秒が壁接触なし** ＝ 相手との接触だった。
接触の瞬間（t=83）は **8m から 1.5m まで加速しながら詰めて、ブレーキがかかっていない**:
    82.06  8.20m  加速+0.7 / 82.98  3.86m  加速+0.4 / 83.29  1.53m  微減速-0.3
    83.59  衝突 -22.8、以後 1.39m/s に10秒張り付き

原因は `core/race_tactics.py` の**前方保護の抜け穴**:
    cap = inf が既定で、ACC は `sep < pass_clearance` **かつ `not ramped`** のときだけ。
    `ramped`（指令した横シフトを出し切った）だけで **cap が inf に解放される**。
    接触時は off=-0.80/-0.80 ＝ ramped=True。しかし横の間隔 0.80m は
    **車幅 1.30m 未満で重なったまま**。＝ 出切っていないのに出切った判定。
⚠️ MPPI は bt_navigator の 🛑EmergencyStop を**購読していない**ので、他に保護が無い。

署名（ピア提案）: 急減速 < -8m/s² かつ 前方6m以内に相手 かつ **直前1秒の減速 > -1m/s²**
                （＝ぶつかる直前までブレーキをかけていない）

使い方: python3 rear_end_signature.py <run_dir> [run_dir ...]
"""
import argparse
import math
import os

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def load(d):
    bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    if not os.path.exists(bag):
        return None, None
    S, R = [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = {}
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            if sch.name not in dec:
                dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
            o = dec[sch.name](m.data)
            t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                p, q = o.pose.pose.position, o.pose.pose.orientation
                S.append((t, p.x, p.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z)),
                          o.twist.twist.linear.x))
            else:
                R.append((t, [(v.position.x, v.position.y) for v in o.vehicles]))
    return (np.array(S) if S else None), R


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--decel", type=float, default=-8.0)
    ap.add_argument("--near", type=float, default=6.0)
    ap.add_argument("--prior", type=float, default=-1.0,
                    help="直前1秒の減速がこれより大きい（＝ブレーキしていない）ものだけ数える")
    a = ap.parse_args()
    print(f"  {'走行':<16}{'枠':<4}{'制御器':<6}{'追突署名':>9}{'うち無制動':>11}{'最大|a|':>9}")
    for run in a.runs:
        run = run.rstrip("/")
        for p in (1, 2, 3):
            d = f"{run}/d{p}"
            lg = f"{d}/autoware.log"
            if not os.path.isdir(d) or not os.path.exists(lg):
                continue
            t = open(lg, errors="ignore").read(3_000_000)
            who = "MPPI" if "mppi_controller" in t else (
                  "MPC" if "[mpc_controller" in t else "ghost")
            if who == "ghost":
                continue
            S, R = load(d)
            if S is None or not R:
                continue
            ts, xs, ys, _ps, vs = S[:, 0], S[:, 1], S[:, 2], S[:, 3], S[:, 4]
            dt = np.diff(ts, prepend=ts[0] - 0.033)
            acc = np.gradient(vs, ts)
            rt = np.array([r[0] for r in R])
            hits, nobrake, worst = 0, 0, 0.0
            last = -9.9
            for i in range(5, len(ts)):
                if acc[i] > a.decel or ts[i] - last < 2.0:
                    continue
                j = int(np.argmin(np.abs(rt - ts[i])))
                if abs(rt[j] - ts[i]) > 0.5 or not R[j][1]:
                    continue
                near = min(math.hypot(ox - xs[i], oy - ys[i]) for ox, oy in R[j][1])
                if near > a.near or near < 0.05:
                    continue
                hits += 1
                last = ts[i]
                worst = min(worst, acc[i])
                # 直前1秒の減速（＝ブレーキをかけていたか）
                k = np.searchsorted(ts, ts[i] - 1.0)
                if k < i and np.min(acc[k:i]) > a.prior:
                    nobrake += 1
            print(f"  {os.path.basename(run):<16}P{p:<3}{who:<6}{hits:9d}{nobrake:11d}"
                  f"{worst:9.1f}")
    print("\n  ⚠️ 「うち無制動」＝ぶつかる直前1秒にブレーキをかけていない件数。"
          "これが多いなら保護が届いていない。")


if __name__ == "__main__":
    main()
