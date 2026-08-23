#!/usr/bin/env python3
"""「速度を落とさずさっとよける」を数値化する。

なぜ（2026-08-23 利用者）
「特に速度を落とさずさっとよければポイント高い。レースの勝負の分かれ目はそこ。」
主指標の **v<4 秒/周**（R²=0.83）は**結果**で、この指標は**原因**を測る。

遭遇ごとに3つ測る:
    速度維持率 = 遭遇中の最低速度 / 遭遇開始時の速度   （1.0 に近いほど落としていない）
    横移動     = 遭遇開始から2秒で動いた横距離[m]      （大きいほど「さっと」よけた）
    所要       = 相手を追い越すまで（または遭遇が終わるまで）の秒数

「さっとよけた」の判定: **速度維持率 >= 0.9 かつ 横移動 >= 1.0m**

⚠️ 前後の判定は**参照線の弧長**で行う（自車姿勢基準だと楔で偽の通過が出る）。
⚠️ 弧長は折り目で跳ぶので ±半周に畳み、跳び(>30m)は捨てる。

使い方: python3 evasion_quality.py <run_dir> [run_dir ...]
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
    ap.add_argument("--near", type=float, default=15.0)
    a = ap.parse_args()
    ref = np.loadtxt(CSV, delimiter=",", skiprows=1)
    s, rx, ry, rpsi = ref[:, 0], ref[:, 1], ref[:, 2], ref[:, 3]
    tot = float(s[-1])

    def proj(px, py):
        i = int(np.argmin((rx - px) ** 2 + (ry - py) ** 2))
        dx, dy = px - rx[i], py - ry[i]
        lat = -math.sin(rpsi[i]) * dx + math.cos(rpsi[i]) * dy
        return float(s[i]), lat

    print(f"  {'走行':<16}{'枠':<4}{'制御器':<6}{'遭遇':>5}{'速度維持':>9}"
          f"{'2秒横移動':>11}{'さっと%':>9}{'所要中央':>9}")
    for run in a.runs:
        run = run.rstrip("/")
        for p in (1, 2, 3):
            d = f"{run}/d{p}"
            lg, bag = f"{d}/autoware.log", f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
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
            if len(E) < 100 or not R:
                continue
            E = np.array(E)
            rt = np.array([r[0] for r in R])
            # 遭遇: 相手が前方 near 以内（弧長で前）にいる連続区間
            inenc, enc = False, []
            cur = None
            for k in range(len(E)):
                tt, ex, ey, ev = E[k]
                j = int(np.argmin(np.abs(rt - tt)))
                ahead = False
                if abs(rt[j] - tt) < 0.5:
                    es, elat = proj(ex, ey)
                    for ox, oy in R[j][1]:
                        if math.hypot(ox - ex, oy - ey) > a.near:
                            continue
                        os_, _ = proj(ox, oy)
                        ds = (os_ - es + tot / 2) % tot - tot / 2
                        if 0.5 < ds < a.near:
                            ahead = True
                            break
                if ahead and not inenc:
                    inenc, cur = True, [(tt, ev, elat)]
                elif ahead:
                    cur.append((tt, ev, elat))
                elif inenc:
                    inenc = False
                    if len(cur) > 10 and cur[0][1] > 2.0:
                        enc.append(cur)
                    cur = None
            if not enc:
                continue
            keep, lat2, quick, dur = [], [], 0, []
            for c in enc:
                v0 = c[0][1]
                vmin = min(x[1] for x in c)
                keep.append(vmin / max(v0, 1e-3))
                t2 = [x for x in c if x[0] - c[0][0] <= 2.0]
                dl = max(abs(x[2] - c[0][2]) for x in t2) if t2 else 0.0
                lat2.append(dl)
                dur.append(c[-1][0] - c[0][0])
                if keep[-1] >= 0.9 and dl >= 1.0:
                    quick += 1
            print(f"  {os.path.basename(run):<16}P{p:<3}{who:<6}{len(enc):5d}"
                  f"{np.median(keep):9.2f}{np.median(lat2):11.2f}"
                  f"{100*quick/len(enc):8.0f}%{np.median(dur):9.1f}")
    print("\n  「さっと」= 速度維持率>=0.9 かつ 2秒で横1.0m以上。"
          "⚠️ 前後判定は弧長基準（自車姿勢だと楔で偽の通過が出る）。")


if __name__ == "__main__":
    main()
