#!/usr/bin/env python3
"""脱出時に「実際にどれだけ空いていたか」を占有格子から測る。

なぜ要るか
----------
脱出の距離・時間・舵はすべて**固定値**である（racing.yaml）:

    escape_reverse_sec: 3.0        後退の時間
    escape_forward_sec: 2.5        前進の時間
    escape_forward_progress_m: 0.5 前進で要求する進み
    escape_forward_steer_open_deg: 20.0

状態を見ているのは**方向（左右）だけ**で、しかもその測定は `free_space`（車体の真横へ
レイを飛ばす）に依存しており、**コーナーでは走行可能な方向ではなく内側の壁を返す**。
実測では「車はほとんど動いていないのに右の空きが5秒で 6.60→1.90m と変化」し、
1秒ごとに舵が反転して壁へ寄った（壁接触4件すべてがリカバリー中の這い速度 1.10-1.20m/s）。
この値を上限に使った版はペナルティ 6→15件に悪化して差し戻されている。

＝ **状態に応じて動かしたいなら、まず壁の位置を正しく測れる必要がある。**
占有格子（地図）は唯一の非循環な出所で、線ずらしの検証でも使った。

測るもの
--------
車体の外周から、進行方向を基準に「後ろ・左・右・前」へどれだけ空いているか。
車体は base_link から 前1.55 / 後-0.51 / 半幅0.65（vehicle_info より）。
各方向について**車体の該当する角と辺の中点から複数本**飛ばし、その最小を取る
（1本だけだと角が引っかかる場合を見落とす）。
"""
import math
import sys
from pathlib import Path

_PKG = Path(__file__).resolve().parents[1] / "workspace/src/aichallenge_submit/multi_purpose_mpc_ros"
sys.path.insert(0, str(_PKG / "scripts"))

FRONT, REAR, HALF = 1.55, -0.51, 0.65
LIMIT = 8.0
STEP = 0.05


def _probe_points(direction):
    """その方向を測るときの発射点（車体座標）。角と辺の中点。"""
    if direction == "back":
        return [(REAR, -HALF), (REAR, 0.0), (REAR, +HALF)]
    if direction == "front":
        return [(FRONT, -HALF), (FRONT, 0.0), (FRONT, +HALF)]
    if direction == "left":
        return [(FRONT, +HALF), ((FRONT + REAR) / 2, +HALF), (REAR, +HALF)]
    return [(FRONT, -HALF), ((FRONT + REAR) / 2, -HALF), (REAR, -HALF)]


_DIR_VEC = {"front": (1.0, 0.0), "back": (-1.0, 0.0),
            "left": (0.0, 1.0), "right": (0.0, -1.0)}


def room(x, y, yaw, direction, occupied_fn):
    """(x,y,yaw) の車体から direction へ空いている距離[m]。車体外周からの値。"""
    c, s = math.cos(yaw), math.sin(yaw)
    dxb, dyb = _DIR_VEC[direction]
    dx, dy = c * dxb - s * dyb, s * dxb + c * dyb
    best = LIMIT
    for px, py in _probe_points(direction):
        ox, oy = x + c * px - s * py, y + s * px + c * py
        d = 0.0
        while d < LIMIT:
            d += STEP
            if occupied_fn(ox + dx * d, oy + dy * d):
                break
        best = min(best, d)
    return best


def all_rooms(x, y, yaw, occupied_fn):
    return {k: room(x, y, yaw, k, occupied_fn) for k in _DIR_VEC}


def get_occupied():
    """占有格子の判定関数を返す（mppi_overtake_iso の実装を借りる）。"""
    import mppi_overtake_iso as iso
    return iso.occupied


if __name__ == "__main__":
    occ = get_occupied()
    import numpy as np
    raw = np.loadtxt(_PKG / "env/final_ver3/traj_mincurv_opt2.csv", delimiter=",", skiprows=1)
    print("=== 自己検査: 参照線上の各点で四方の空きを測る ===")
    bad = 0
    for i in range(0, len(raw), 40):
        x, y, psi = raw[i, 1], raw[i, 2], raw[i, 3]
        r = all_rooms(x, y, psi, occ)
        flag = "" if min(r.values()) > 0.05 else "  ⚠️車体が壁に接触"
        if min(r.values()) <= 0.05:
            bad += 1
        print(f"  s={raw[i,0]:6.1f}  前{r['front']:5.2f} 後{r['back']:5.2f} "
              f"左{r['left']:5.2f} 右{r['right']:5.2f}{flag}")
    print(f"\n  参照線上で車体が壁に触れる点: {bad} 件（0 であるべき）")
