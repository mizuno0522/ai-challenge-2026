"""楔の型の「正解」を占有格子から再構成して、分類器の特異度を測る（09-10・§102.24）。

【なぜ要るか】事前登録した合格線は「型の比率がオフライン集計（壁 65%）に近づくこと」だった。
しかし調べると、**オフラインの 65% と分類器の 35-42% は測り方が 2 つ違う**:

    オフライン集計  … **エピソード窓内（発火→10m離れるまで）の最小** 隅距離・閾値 ≈0.8 m
    実行時の分類器  … **発火の瞬間**の隅距離・閾値 0.5 m

再現（24 エピソード）:  発火の瞬間×0.5m → 37.5%  ／  窓内の最小×0.8m → **66.7%**（≒65%）

⚠️ 分類器は**発火の瞬間に処置を決める**ので、窓内の最小（＝未来）は原理的に使えない。
   ＝ 元の合格線は**閾値を比率に合わせない限り満たせない**が、それは合格線自身が禁じている。
   ⇒ 比率ではなく**特異度**（誤検出と取りこぼしの両方）で測る。これは同型で 6 回落ちた穴。

【この道具の検証】分類器がログに書いた `壁=` と、直前の `🏁ego` から再計算した 4 隅を
突き合わせて **中央差 +0.00 m・|差|<0.3 が 95%（n=43）**。＝再計算は実コードと一致する。

使い方: python3 wedge_wall_truth.py output/duel4_wedge2.manifest
"""
import collections
import glob
import os
import re
import statistics as st
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

ENV = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
# 車体 4 隅（vehicle_info）。core/mppi.py の body_front/rear/half_width と同じ値。
CORNERS = [(1.554, 0.650), (1.554, -0.650), (-0.510, 0.650), (-0.510, -0.650)]
WALL_TRUTH_M = 0.8      # 「本当は壁型だった」の線（オフライン集計を再現する値）
WINDOW_M = 10.0         # エピソードの窓＝発火から 10 m 離れるまで（オフラインと同じ）
WINDOW_SEC = 40.0

_occ = np.array(Image.open(ENV + "occupancy_grid_map.pgm")) < 128
_H, _W = _occ.shape
_RES, _OX, _OY = 0.1, 89608.69387016428, 43117.15165326744
_D = distance_transform_edt(~_occ) * _RES

EGO = re.compile(r"\[(\d{10}\.\d+)\].*🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=([-+\d.]+) v=([-+\d.]+)")
ESC = re.compile(r"\[(\d{10}\.\d+)\].*Escape started \(dir=(\w+), streak=(\d+)\).*型=(\w+)")
ESC_W = re.compile(r"\[(\d{10}\.\d+)\].*Escape started .*型=(\w+) cap=\S+ 壁=([\d.]+)m")


def corner_min(x, y, yaw):
    cs, sn = np.cos(yaw), np.sin(yaw)
    m = 1e9
    for dx, dy in CORNERS:
        px, py = x + dx * cs - dy * sn, y + dx * sn + dy * cs
        c = int(np.clip((px - _OX) / _RES, 0, _W - 1))
        r = int(np.clip(_H - 1 - (py - _OY) / _RES, 0, _H - 1))
        m = min(m, float(_D[r, c]))
    return m


def run_dirs(args):
    out = []
    for a in args:
        if os.path.isdir(a):
            out.append(a)
        elif a.endswith(".manifest"):
            base = os.path.dirname(os.path.abspath(a))
            for line in open(a):
                f = line.split("\t")
                if len(f) > 1 and re.match(r"^\d{8}-\d{6}$", f[1].strip()):
                    d = os.path.join(base, f[1].strip())
                    if os.path.isdir(d):
                        out.append(d)
        else:
            out.extend(sorted(glob.glob(a)))
    return out


def main(args):
    rows, check = [], []
    for d in run_dirs(args):
        for log in sorted(glob.glob(os.path.join(d, "d*", "autoware.log"))):
            txt = open(log, errors="ignore").read()
            ego = [(float(a), float(b), float(c), float(e), float(f))
                   for a, b, c, e, f in EGO.findall(txt)]
            if not ego:
                continue
            et = np.array([z[0] for z in ego])
            # ★計器の検証（陽性対照）: ログの 壁= と再計算を突き合わせる
            for t, kind, wl in ESC_W.findall(txt):
                j = max(int(np.searchsorted(et, float(t))) - 1, 0)
                check.append(corner_min(ego[j][1], ego[j][2], ego[j][3]) - float(wl))
            for t, dirn, streak, kind in ESC.findall(txt):
                if int(streak) != 0:
                    continue            # エピソード初回だけ（§102.20）
                t = float(t)
                j = max(int(np.searchsorted(et, t)) - 1, 0)
                x0, y0 = ego[j][1], ego[j][2]
                mins = []
                for (tt, x, y, yaw, v) in ego[j:]:
                    if np.hypot(x - x0, y - y0) > WINDOW_M or tt - t > WINDOW_SEC:
                        break
                    mins.append(corner_min(x, y, yaw))
                if mins:
                    rows.append((kind, mins[0], min(mins)))

    if check:
        ch = np.array(check)
        print(f"★計器の検証: 再計算 − ログの壁 = 中央 {np.median(ch):+.2f} m / "
              f"|差|<0.3 が {np.mean(np.abs(ch) < 0.3):.0%} (n={len(ch)})")
        if abs(np.median(ch)) > 0.15 or np.mean(np.abs(ch) < 0.3) < 0.8:
            print("  ⚠️ 一致していない。再計算側の欠陥を先に直すこと（以下は読まない）")
    if not rows:
        print("エピソードが 0 件"); return

    print(f"\nエピソード初回 {len(rows)} 件")
    print(f"{'発火時の型':9s} {'件数':>4s} {'発火時の隅':>10s} {'窓内の最小':>10s}")
    by = collections.defaultdict(list)
    for k, at, mn in rows:
        by[k].append((at, mn))
    for k in sorted(by):
        v = by[k]
        print(f"{k:9s} {len(v):4d} {st.median([z[0] for z in v]):10.2f} "
              f"{st.median([z[1] for z in v]):10.2f}")

    print(f"\n--- 比率（測り方で変わることの再現）")
    for th in (0.5, 0.8, 1.0):
        a = sum(1 for _, at, mn in rows if at < th) / len(rows)
        b = sum(1 for _, at, mn in rows if mn < th) / len(rows)
        print(f"  閾値 {th} m: 発火の瞬間 {a:5.1%} / 窓内の最小 {b:5.1%}"
              + ("   ← オフライン集計 65% を再現する組" if th == 0.8 else ""))

    print(f"\n--- ★特異度（正解＝窓内の最小 < {WALL_TRUTH_M} m）")
    tp = sum(1 for k, at, mn in rows if k == "wall" and mn < WALL_TRUTH_M)
    fp = sum(1 for k, at, mn in rows if k == "wall" and mn >= WALL_TRUTH_M)
    fn = sum(1 for k, at, mn in rows if k != "wall" and mn < WALL_TRUTH_M)
    tn = sum(1 for k, at, mn in rows if k != "wall" and mn >= WALL_TRUTH_M)
    prec = tp / max(tp + fp, 1)
    rec = tp / max(tp + fn, 1)
    print(f"  壁と判定 かつ 正解も壁 (TP) {tp:3d}    壁と判定だが違う (FP) {fp:3d}")
    print(f"  見逃し            (FN) {fn:3d}    正しく非壁       (TN) {tn:3d}")
    print(f"  ★適合率(誤検出の少なさ) {prec:.1%}   ★再現率(取りこぼしの少なさ) {rec:.1%}")
    print(f"\n  合格線（09-10 08:55・6/32 レース時点で事前登録）:")
    print(f"    ★適合率 >= 75%  … 壁型の処置を非壁型に当てないこと（08-18 の成果を守る側）")
    print(f"    再現率は**参考**  … 取りこぼしは「効く範囲が狭い」だけで害にならない")
    print(f"  ⇒ {'合格' if prec >= 0.75 else '不合格'}（適合率 {prec:.1%}）"
          + ("" if tp + fp >= 20 else f"  ⚠️ ただし壁と判定した件数が {tp+fp} 件で本数不足"))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
