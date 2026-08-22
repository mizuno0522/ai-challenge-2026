#!/usr/bin/env python3
"""2走行を **同じ s の格子** に載せて対で比べる（関門B用）。

なぜこの形か（ピアの設計・2026-08-22）
--------------------------------------
⚠️ **自車の速度や余裕で層別してはいけない。** どちらも**制御器が選んだ結果**なので、
   条件にすると両者で中身の違う母集団を比べることになる。実際それをやって
   「MPPI は追い越し中に壁へ寄らない(p10 1.11 対 0.14m)」という結論を出したが、
   正体は「MPPI 側は詰まる相手に当たらなかった」だった（相手が1周254.7秒 対 2周）。

層別は**外生変数だけ**で行う:
    第1層  弧長 s の 1m 格子 … 地図の幾何。制御器は選べない
    第2層  相手との縦ギャップ … 決定的ゴースト相手なら外生

さらに⚠️ **脱出中と復帰直後は除く**。脱出中は mpc_controller が
`_update_reverse_escape` で **ソルバごと迂回**する（BT が舵と方向を決める）ので、
そこの挙動は「制御器の性能」ではない。壁46件のうち8件(17%)が脱出中だった。

指標は **4隅クリアランスの p10** と **<0.15m 滞在率**。件数は使わない
（同一走行が stride 4 で30件・stride 2 で46件と、サンプリング間隔で変わる）。

使い方:
    python3 paired_corner_safety.py <armA_run> <armB_run>
"""
import json
import math
import os
import re
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ENV = ("/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/"
       "multi_purpose_mpc_ros/env/final_ver3/")
CORNERS = [(1.554, 0.650), (1.554, -0.650), (-0.510, 0.650), (-0.510, -0.650)]
TIGHT = 0.15
S_STEP = 1.0

_occ = np.array(Image.open(ENV + "occupancy_grid_map.pgm")) < 128
_H, _W = _occ.shape
_RES, _OX, _OY = 0.1, 89608.69387016428, 43117.15165326744
_DIST = distance_transform_edt(~_occ) * _RES
_line = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1)
_S, _LX, _LY = _line[:, 0], _line[:, 1], _line[:, 2]
_TOTAL = float(_S[-1])


def _clearance(x, y):
    c = np.clip(((x - _OX) / _RES).astype(int), 0, _W - 1)
    r = np.clip((_H - 1 - (y - _OY) / _RES).astype(int), 0, _H - 1)
    return _DIST[r, c]


def load(run):
    """s ごとの最小クリアランスと、相手との縦ギャップを返す。"""
    bag = f"{run}/d1/rosbag2_autoware/rosbag2_autoware_0.mcap"
    log = open(f"{run}/d1/autoware.log", errors="replace").read()
    T, X, Y, P, V = [], [], [], [], []
    riv = []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = {}
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            if sch.name not in dec:
                dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
            d = dec[sch.name](m.data)
            t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                p, q = d.pose.pose.position, d.pose.pose.orientation
                T.append(t); X.append(p.x); Y.append(p.y)
                P.append(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                    1 - 2 * (q.y * q.y + q.z * q.z)))
                V.append(d.twist.twist.linear.x)
            else:
                riv.append((t, [(v.position.x, v.position.y) for v in d.vehicles]))
    T, X, Y, P, V = map(np.array, (T, X, Y, P, V))

    clr = np.full(len(T), 9.0)
    for dx, dy in CORNERS:
        clr = np.minimum(clr, _clearance(X + dx * np.cos(P) - dy * np.sin(P),
                                         Y + dx * np.sin(P) + dy * np.cos(P)))
    idx = np.array([int(np.argmin((_LX - x) ** 2 + (_LY - y) ** 2)) for x, y in zip(X, Y)])
    s = _S[idx]

    # ⚠️ 脱出中・復帰直後は「制御器の性能」ではないので除く
    ev = [(float(t), src) for t, src in
          re.findall(r"\[(\d{10}\.\d+)\][^\n]*📤 出力: 出所=(\S+)", log)]
    keep = np.ones(len(T), bool)
    if ev:
        st = np.array([e[0] for e in ev])
        for i, t in enumerate(T):
            j = int(np.searchsorted(st, t) - 1)
            if 0 <= j < len(ev) and t - st[j] < 2.0:
                if "Escape" in ev[j][1] or "復帰済" in ev[j][1]:
                    keep[i] = False

    # 相手との縦ギャップ（弧長差）
    gap = np.full(len(T), np.nan)
    if riv:
        rt = np.array([r[0] for r in riv])
        for i, t in enumerate(T):
            j = int(np.argmin(np.abs(rt - t)))
            if abs(rt[j] - t) < 0.5 and riv[j][1]:
                best = None
                for rx, ry in riv[j][1]:
                    k = int(np.argmin((_LX - rx) ** 2 + (_LY - ry) ** 2))
                    d = (_S[k] - s[i]) % _TOTAL
                    d = d - _TOTAL if d > _TOTAL / 2 else d
                    if d > 0 and (best is None or d < best):
                        best = d
                if best is not None:
                    gap[i] = best
    return dict(s=s[keep], clr=clr[keep], v=V[keep], gap=gap[keep])


def grid(d):
    """s の 1m 格子へ落とす（各セルの最小クリアランス＝最悪値を採る）。"""
    nb = int(_TOTAL / S_STEP) + 1
    out = np.full(nb, np.nan)
    g = np.full(nb, np.nan)
    b = (d["s"] / S_STEP).astype(int)
    for i in range(len(b)):
        k = b[i]
        if np.isnan(out[k]) or d["clr"][i] < out[k]:
            out[k] = d["clr"][i]
            g[k] = d["gap"][i]
    return out, g


def main(a, b):
    for r in (a, b):
        p = f"{r}/d1-result-details.json"
        if os.path.exists(p):
            j = json.load(open(p))
            laps = j.get("laps", [])
            print(f"  {r.split('/')[-1]}: 自車 {j.get('lap_count')}周 "
                  f"最速{min(laps):.1f}秒" if laps else "")
        p2 = f"{r}/d2-result-details.json"
        if os.path.exists(p2):
            j2 = json.load(open(p2))
            l2 = j2.get("laps", [])
            print(f"      相手 {j2.get('lap_count')}周 最速{min(l2):.1f}秒"
                  if l2 else "      相手 0周")
    A, gA = grid(load(a))
    B, gB = grid(load(b))
    both = ~np.isnan(A) & ~np.isnan(B)
    print(f"\n同じ s 格子で比較できたセル: {both.sum()} / {len(A)}")
    d = B[both] - A[both]
    print(f"  クリアランスの対差 (B-A)  中央 {np.median(d):+.3f}m  "
          f"p10 {np.percentile(d,10):+.3f}  p90 {np.percentile(d,90):+.3f}")
    print(f"  B が広い格子の割合 {100*np.mean(d>0):.0f}%")
    print(f"  A の p10 {np.percentile(A[both],10):.2f}m / B の p10 {np.percentile(B[both],10):.2f}m")
    print(f"  A の <0.15m {100*np.mean(A[both]<TIGHT):.1f}% / B {100*np.mean(B[both]<TIGHT):.1f}%")
    for lo, hi in ((0, 5), (5, 10), (10, 20)):
        m = both & ~np.isnan(gA) & ~np.isnan(gB) & (gA >= lo) & (gA < hi) & (gB >= lo) & (gB < hi)
        if m.sum() < 10:
            continue
        dd = B[m] - A[m]
        print(f"  ギャップ {lo}-{hi}m: n={m.sum():4d} 対差 中央 {np.median(dd):+.3f}m "
              f"A p10 {np.percentile(A[m],10):.2f} B p10 {np.percentile(B[m],10):.2f}")


if __name__ == "__main__":
    main(sys.argv[1].rstrip("/"), sys.argv[2].rstrip("/"))
