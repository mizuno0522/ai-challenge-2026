#!/usr/bin/env python3
"""追い越しの成功数と「相手より遅い時間」を測る（②の副指標）。

なぜ（2026-08-23）
`ramped_min_gap_m`（追突対策）は「横の待ちは解放したまま**縦の車間だけ守る**」設計だが、
`cap` が残る時間が延びれば**着手が遅れる**。＝「ぶつからないが抜けない」への退行を検出する。

⚠️ **自車の姿勢基準で前後を数えてはいけない**（ピアが run32 で踏んだ罠）。
   楔で車体が回ると同じ相手が何度も前後を行き来し、**偽の通過が17回**出た。
   ここでは**参照線の弧長**で前後を決める（車体の向きに依存しない）。

判定:
    追い越し成功 = 相手との**弧長の差の符号**が「後→前」に変わった回数（25m以内・折り返し補正あり）
    相手より遅い時間% = 25m以内に相手が居るあいだ、自車速度が相手速度を下回る時間の割合

使い方: python3 overtake_metrics.py <run_dir> [run_dir ...]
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


def load_ref():
    a = np.loadtxt(CSV, delimiter=",", skiprows=1)
    return a[:, 0], a[:, 1], a[:, 2]     # s, x, y


def arc_of(px, py, s, rx, ry):
    i = int(np.argmin((rx - px) ** 2 + (ry - py) ** 2))
    return float(s[i])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--near", type=float, default=25.0)
    a = ap.parse_args()
    s, rx, ry = load_ref()
    total_s = float(s[-1])
    print(f"  {'走行':<16}{'枠':<4}{'制御器':<6}{'追越成功':>9}{'遅い時間%':>11}{'近接秒':>8}")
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
            E, R = [], []
            with open(bag, "rb") as f:
                rd = make_reader(f, decoder_factories=[DecoderFactory()])
                dec = {}
                for sch, ch, m in rd.iter_messages(
                        topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
                    if sch.name not in dec:
                        dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
                    o = dec[sch.name](m.data)
                    tt = m.log_time * 1e-9
                    if ch.topic.endswith("kinematic_state"):
                        pz = o.pose.pose.position
                        E.append((tt, pz.x, pz.y, o.twist.twist.linear.x))
                    else:
                        R.append((tt, [(v.position.x, v.position.y) for v in o.vehicles]))
            if len(E) < 50 or not R:
                continue
            E = np.array(E)
            rt = np.array([r[0] for r in R])
            prev = {}
            passes = 0
            slow_t = 0.0
            near_t = 0.0
            prev_pos = {}
            for k in range(1, len(E)):
                tt, ex, ey, ev = E[k]
                dt = min(0.2, max(0.0, tt - E[k - 1, 0]))
                j = int(np.argmin(np.abs(rt - tt)))
                if abs(rt[j] - tt) > 0.5:
                    continue
                es = arc_of(ex, ey, s, rx, ry)
                for idx, (ox, oy) in enumerate(R[j][1]):
                    if math.hypot(ox - ex, oy - ey) > a.near:
                        continue
                    os_ = arc_of(ox, oy, s, rx, ry)
                    # 折り返し補正: 差を ±半周に畳む
                    dsig = (es - os_ + total_s / 2) % total_s - total_s / 2
                    near_t += dt
                    # 相手の速度（位置差分）
                    if idx in prev_pos:
                        pt, px2, py2 = prev_pos[idx]
                        rv = math.hypot(ox - px2, oy - py2) / max(1e-3, tt - pt)
                        if ev < rv:
                            slow_t += dt
                    prev_pos[idx] = (tt, ox, oy)
                    # ⚠️ 弧長の投影は折り目で跳ぶ（デバッグで -139〜+168 の振れを確認）。
                    #    ヒステリシスを入れ、**しっかり後ろ(-2m)** から
                    #    **しっかり前(+2m)** へ移ったときだけ1回数える。
                    #    跳びを拾わないよう、間の移動量が 30m 未満であることも要求する。
                    st = prev.get(idx)
                    if st is None:
                        prev[idx] = -1 if dsig < -2.0 else (1 if dsig > 2.0 else 0)
                    else:
                        if st <= 0 and dsig > 2.0 and abs(dsig) < 30.0:
                            if st == -1:
                                passes += 1
                            prev[idx] = 1
                        elif dsig < -2.0:
                            prev[idx] = -1
            pct = 100 * slow_t / near_t if near_t > 0 else 0.0
            print(f"  {os.path.basename(run):<16}P{p:<3}{who:<6}{passes:9d}{pct:10.1f}%{near_t:8.1f}")
    print("\n  ⚠️ 追越成功は**弧長基準**（自車姿勢基準だと楔で偽の通過が出る）。")


if __name__ == "__main__":
    main()
