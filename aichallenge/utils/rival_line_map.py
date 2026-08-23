#!/usr/bin/env python3
"""コーナーごとに**相手がどこを走るか**の地図を作る。

なぜ（2026-08-23 利用者）
「曲率的に相手がインをついてくるカーブと、真ん中やアウト気味に走るカーブがあって、
  その特性を理解するといいかも。」

いまの側の選び方は `race_tactics.py:355`:
    `side = 1.0 if lat <= 0.0 else -1.0`   ＝ **相手のいまの横位置の反対**
⚠️ コースの曲率も、**到達地点で左右どちらが広いか**も見ていない。
   memory `wide_side_swaps_at_s70`: s=58→74 で 左5.01→2.48m / 右2.27→4.84m と入れ替わる。
   ＝ 着手時に広かった側が、到達時には狭い側になる。

ここでは弧長を区間に切り、区間ごとに
    相手の横位置の中央値（＋がイン/アウトのどちらかは κ の符号で決まる）
    その区間の κ（曲率）
    走路の左右の余裕
を出す。**相手が毎回インを突く区間**が特定できれば、そこでは最初からアウトを
選ぶ（または着手しない）という判断ができる。

⚠️ これは**地図由来の事実**であって、MPC 較正の定数を持ち込むものではない。
使い方: python3 rival_line_map.py <run_dir> [run_dir ...]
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
    ap.add_argument("--seg", type=float, default=20.0, help="区間長[m]")
    a = ap.parse_args()
    ref = np.loadtxt(CSV, delimiter=",", skiprows=1)
    s, rx, ry, rpsi, rk = ref[:, 0], ref[:, 1], ref[:, 2], ref[:, 3], ref[:, 4]
    tot = float(s[-1])
    nseg = int(tot // a.seg) + 1
    lat_acc = [[] for _ in range(nseg)]

    def proj(px, py):
        i = int(np.argmin((rx - px) ** 2 + (ry - py) ** 2))
        dx, dy = px - rx[i], py - ry[i]
        return float(s[i]), -math.sin(rpsi[i]) * dx + math.cos(rpsi[i]) * dy, float(rk[i])

    for run in a.runs:
        run = run.rstrip("/")
        for p in (1, 2, 3):
            bag = f"{run}/d{p}/rosbag2_autoware/rosbag2_autoware_0.mcap"
            if not os.path.exists(bag):
                continue
            with open(bag, "rb") as f:
                rd = make_reader(f, decoder_factories=[DecoderFactory()])
                dec = None
                for sch, ch, m in rd.iter_messages(topics=["/v2x/vehicle_positions"]):
                    if dec is None:
                        dec = DecoderFactory().decoder_for("cdr", sch)
                    o = dec(m.data)
                    for v in o.vehicles:
                        ss, ll, _ = proj(v.position.x, v.position.y)
                        lat_acc[int(ss // a.seg) % nseg].append(ll)
            break   # 相手の位置は1台ぶん読めば足りる（V2X は全車ぶん載る）

    print(f"  区間長 {a.seg:.0f}m ／ 横位置は**参照線から左が正**")
    print(f"  {'s[m]':>8}{'κ':>8}{'向き':>5}{'相手 横中央':>12}{'p10':>7}{'p90':>7}"
          f"{'n':>7}  傾向")
    for i in range(nseg):
        v = lat_acc[i]
        if len(v) < 30:
            continue
        s0 = i * a.seg
        j = int(np.argmin(np.abs(s - (s0 + a.seg / 2))))
        k = float(rk[j])
        med = float(np.median(v))
        # κ>0 は左カーブ → イン側は左(+)、アウトは右(-)
        if abs(k) < 0.02:
            tag = "直線"
        else:
            insid = 1.0 if k > 0 else -1.0
            if med * insid > 0.3:
                tag = "**相手はイン**"
            elif med * insid < -0.3:
                tag = "相手はアウト"
            else:
                tag = "中央"
        print(f"  {s0:8.0f}{k:+8.3f}{'左' if k>0.02 else ('右' if k<-0.02 else '-'):>5}"
              f"{med:+12.2f}{np.percentile(v,10):+7.2f}{np.percentile(v,90):+7.2f}"
              f"{len(v):7d}  {tag}")


if __name__ == "__main__":
    main()
