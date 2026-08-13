#!/usr/bin/env python3
"""corridor_t48.csv を「占有格子の壁」で頭打ちにする。

なぜ要るのか（2026-08-13）
--------------------------
corridor_t48.csv は壁までの距離を持ち、bt_navigator が corridor_margin(1.30m) を引いて
「出してよい横オフセット」にしている。その値が **測られた起点と、適用される起点が違う**。

  ・csv の各行は自分自身の x_m,y_m から測られている。その起点で検算すると健全で、
    壁より外へ出る行は **3行** しかない。
  ・ところが bt_navigator は ub/lb を **参照線（base trajectory）の点に対する
    オフセット** として使う（shape_offset_by_corridor は out.points[i] の法線に
    offs[i] を載せる）。
  ・そして **csv の x,y は参照線と最大 0.60m ずれている**（0.10m超が100行）。

  結果、**参照線から見ると壁より外を許している行が 59-61行**（過大 中央 0.44m / 最大 1.30m）
  になる。分布は損失地点と一致する:

    T4-T5 (s=147-192)   19行  最大 +0.55m
    楔 T7/T8 (s=255-305) 20行  最大 +0.69m

  ⚠️ 起点の違いだけが効いている。占有判定のしきい値(<100 / <128)も レイの上限(8m / 12m)も
     接線の取り方（前方差分 59行 / 弧長勾配 61行）も原因ではなかった
     （pgm の画素値は 0 と 255 の2値のみ）。
     別セッションが csv 自身の x,y を起点に検算して「>0.30m は3行」と出しており、
     その手順をこちらで再現して完全に一致することを確認済み。**あちらの数字も正しい。**

この2区間は、そのまま**壁に当たっている場所**である:
  race126 t=83.6-97.3 と t=226.3-254.5 の2件（利用者の目視「T4とT5の間で2回、同じパターン」）
  1件目は s=186-189 で lat=-1.02、申告 1.04m に対し**真の限界を約0.5m超えて**停止。
  さらに接触を検知する機構は無い（/localization/acceleration を誰も購読していない）ので、
  ego_speed が1.5秒止まるまで気づけない。

検査の方法: 参照線の法線方向へレイを飛ばし、最初の占有セルに入るまでの距離と csv を比べる。
  接線は2通り（生成器と同じ前方差分 / 弧長勾配）取り、**空きが広いほうを採用**する。
  レイの角度がずれると壁に早く当たって空きを過小に見るので、こうしておけば
  「どちらの取り方でも壁がある」場所しか削らない。

⚠️ これは**対症療法**である。根本原因は **corridor の x,y が参照線と100行ずれていること**で、
   そちらは未着手。生成器を直すならそこ。ここでは適用される起点（参照線）から見て
   矛盾している分だけを安全側へ潰す。

影響（実測）:
    出せるオフセット 中央 3.16 -> 3.10m   1.45m以上を出せる区間 99% -> 98%
    変わる行 208/350（>0.01m）  減少 中央 0.09m  最大 1.30m
    許容が 0.5m 未満になる行 0（現行も0）
  **幅を増やす方向には一切動かない。**

❌ **2026-08-13 に適用を撤回した。このツールは記録として残すが、走らせないこと。**
   適用した版（race128/129）で publish される「出せるオフセット」が想定以上に下がった:
       全周     1.11 -> 0.81m (-0.30)
       楔T7/T8  1.23 -> **0.72m** (-0.51)   ← race129 が115秒を落とした場所
       T4-T5    1.42 -> 1.02m (-0.40)
   指令オフセットの中央も 0.73-0.85m -> 0.55m へ下がり、race128(6.05周・負)/
   race129(5.01周・負, v<1.0 **159.5秒**)と連敗した。直前の race126/127 は
   どちらも 6.05周で勝ち（v<1.0 44.8 / 5.9秒）。
   ⚠️ 事前見積もり「中央 3.16->3.10m、1.45m以上 99->98%」は **行ごとの生の値** の
   統計で、測る量が誤っていた。実際に使われるのは **35m窓の最小値を shape で割った値**
   なので、208行を中央0.09mずつ削ると窓の最小値がごっそり下がる。
   再挑戦するなら、行ごとではなく **publish される sustain 値** で影響を見積もること。

使い方:
    python3 clamp_corridor_to_wall.py            # 差分を表示するだけ
    python3 clamp_corridor_to_wall.py --write    # corridor_t48.csv を書き換える
"""
import math
import os
import sys

import numpy as np
from PIL import Image

ENV = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "env", "final_ver3")
ENV = os.path.normpath(ENV)
RES, OX, OY = 0.1, 89608.69387016428, 43117.15165326744
MIN_TANGENT_STEP = 0.30    # make_corridor.py と同じ
MAXD = 12.0
STEP = 0.05
MARGIN = 1.30              # bt_navigator の corridor_margin（影響の見積り用）


def load_occ():
    occ = np.array(Image.open(os.path.join(ENV, "occupancy_grid_map.pgm"))) < 128
    return occ, occ.shape


def tangents(x, y):
    """刻みが MIN_TANGENT_STEP 未満なら次の点まで飛ばす前方差分（生成器と同じ）。"""
    n = len(x)
    tan = np.zeros(n)
    for i in range(n):
        j = (i + 1) % n
        d = math.hypot(x[j] - x[i], y[j] - y[i])
        guard = 0
        while d < MIN_TANGENT_STEP and guard < n:
            j = (j + 1) % n
            d = math.hypot(x[j] - x[i], y[j] - y[i])
            guard += 1
        tan[i] = math.atan2(y[j] - y[i], x[j] - x[i])
    return tan


def wall_distance(x, y, nx, ny, occ, H, W, sign):
    """参照線から法線方向へ進み、最初の占有セルに入るまでの距離[m]。"""
    n = len(x)
    d = np.full(n, MAXD)
    alive = np.ones(n, bool)
    t = 0.0
    while t < MAXD and alive.any():
        t += STEP
        px = x + sign * nx * t
        py = y + sign * ny * t
        c = np.clip(((px - OX) / RES).astype(int), 0, W - 1)
        r = np.clip((H - 1 - ((py - OY) / RES)).astype(int), 0, H - 1)
        hit = occ[r, c]
        newly = alive & hit
        d[newly] = t - STEP
        alive &= ~hit
    return d


def main():
    write = "--write" in sys.argv
    traj = np.loadtxt(os.path.join(ENV, "traj_mincurv_opt2.csv"), delimiter=",", skiprows=1)
    x, y = traj[:, 1], traj[:, 2]
    occ, (H, W) = load_occ()
    # 【接線は2通り取り、空きは広いほうを採用する・2026-08-13】
    # レイの角度が少しでもずれると壁に早く当たり、空きを**過小**に見積もる。
    # 別セッションが勾配ベースの接線で検算したところ超過行が 61 -> 3 まで減った。
    # どちらの取り方でも「壁がある」と言う場所しか削らないよう、max を取る。
    tan_a = tangents(x, y)                                    # 生成器と同じ前方差分
    s_arc = np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    tan_b = np.arctan2(np.gradient(y, s_arc), np.gradient(x, s_arc))   # 勾配ベース
    nx, ny = -np.sin(tan_a), np.cos(tan_a)
    nx_b, ny_b = -np.sin(tan_b), np.cos(tan_b)

    path = os.path.join(ENV, "corridor_t48.csv")
    cur = np.loadtxt(path, delimiter=",", skiprows=1)
    if len(cur) != len(x):
        sys.exit(f"行数が合わない: corridor {len(cur)} / traj {len(x)}")
    ub, lb = cur[:, 2].copy(), (-cur[:, 3]).copy()

    wu = np.maximum(wall_distance(x, y, nx, ny, occ, H, W, +1),
                    wall_distance(x, y, nx_b, ny_b, occ, H, W, +1))
    wl = np.maximum(wall_distance(x, y, nx, ny, occ, H, W, -1),
                    wall_distance(x, y, nx_b, ny_b, occ, H, W, -1))
    nub = np.minimum(ub, wu)
    nlb = np.minimum(lb, wl)

    over = np.maximum(ub - wu, lb - wl)
    bad = over > 0.3
    print(f"壁より外まで許していた行: **{int(bad.sum())}/{len(ub)}**  "
          f"過大 中央 {np.median(over[bad]):.2f}m 最大 {over[bad].max():.2f}m")
    for a, b, nm in ((147, 192, "T4-T5"), (255, 305, "楔 T7/T8")):
        m = np.zeros(len(ub), bool)
        m[a:b + 1] = True
        print(f"  {nm:10s} 該当 {int((bad & m).sum()):3d}行  最大 {over[m].max():+.2f}m")

    old = np.maximum(ub - MARGIN, lb - MARGIN)
    new = np.maximum(nub - MARGIN, nlb - MARGIN)
    ch = new < old - 0.01
    print(f"\n出せるオフセット(良い側) 中央 {np.median(old):.2f} -> {np.median(new):.2f}m   "
          f"1.45m以上 {100*np.mean(old>=1.45):.0f}% -> {100*np.mean(new>=1.45):.0f}%")
    print(f"変わる行 {int(ch.sum())}/{len(ub)}  減少 中央 {np.median((old-new)[ch]):.2f}m  "
          f"最大 {(old-new).max():.2f}m   許容0.5m未満の行 {int((old<0.5).sum())} -> "
          f"{int((new<0.5).sum())}")
    print(f"幅が増えた行: {int((new > old + 1e-9).sum())}（0 でなければ異常）")

    if not write:
        print("\n（--write を付けると corridor_t48.csv を書き換えます）")
        return
    with open(path, "w") as f:
        f.write("x_m,y_m,ub_m,lb_m\n")
        for i in range(len(ub)):
            f.write(f"{cur[i,0]:.4f},{cur[i,1]:.4f},{nub[i]:.4f},{-nlb[i]:.4f}\n")
    print(f"\n書き換えました: {path}")


if __name__ == "__main__":
    main()
