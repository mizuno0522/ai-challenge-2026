#!/usr/bin/env python3
"""発進の交通型・第 1 段探索の集計（P1b の設計・2026-09-02 夜）。

    python3 aichallenge/utils/abeam_stage1.py [manifest ...]

腕を [base, base2, treat, treat2] で回した duel4 manifest を読み、rot ごとに決まる
(P3, P4) の 4 セル（base/base・treat/base・base/treat・treat/treat）別に

  ・P3-P4 の最接近距離（発進 15 秒以内）… 押す側の主計器。基線 1.87 m・sd 0.11
  ・P4 の 6 秒間の横移動 … 基線 +3.58 m
  ・P3 の lap1 壁（生件数） … 押される側の結果指標。基線 1.55 件/レース

を出す。⚠️ 最接近は**まず値の羅列を見る**（二峰の教訓・[[distribution_shape_before_metric]]）。
"""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
from lap1_grid import load_run

ROOT = "/home/mizuno/aichallenge-racingkart"
S, X, Y, PSI, K = course_map.load_line()


def lat_of(x, y, k):
    i = int(np.argmin((X - x[k]) ** 2 + (Y - y[k]) ** 2))
    return float(-np.sin(PSI[i]) * (x[k] - X[i]) + np.cos(PSI[i]) * (y[k] - Y[i]))


def one_race(run):
    d = os.path.join(ROOT, "output", run)
    cars = load_run(d)
    if len(cars) < 4:
        return None
    t3, x3, y3, v3, _, t03 = cars[3]
    t4, x4, y4, v4, _, t04 = cars[4]
    best = 1e9
    for dt in np.arange(0.0, 15.0, 0.1):
        k3 = int(min(np.searchsorted(t3, t03 + dt), len(t3) - 1))
        k4 = int(min(np.searchsorted(t4, t04 + dt), len(t4) - 1))
        best = min(best, float(np.hypot(x3[k3] - x4[k4], y3[k3] - y4[k4])))
    k0 = int(min(np.searchsorted(t4, t04), len(t4) - 1))
    k6 = int(min(np.searchsorted(t4, t04 + 6.0), len(t4) - 1))
    dlat4 = lat_of(x4, y4, k6) - lat_of(x4, y4, k0)
    f = os.path.join(d, "d3-result-details.json")
    w3 = 0
    if os.path.exists(f):
        ev = json.load(open(f)).get("penalty_events", [])
        w3 = sum(1 for e in ev if e.get("kind") == "wall" and e.get("lap") == 1)
    return best, dlat4, w3


def kind(name):
    return "base" if name.startswith("base") else "treat"


def main(mfs):
    cells = {}
    for mf in mfs:
        setting = os.path.basename(mf).replace("duel4_ab_", "").replace(".manifest", "")
        for ln in open(mf):
            p = ln.rstrip("\n").split("\t")
            if len(p) < 6:
                continue
            hz = [float(x) for x in p[6].replace("hz=", "").split() if x not in ("?", "")]
            if hz and min(hz) < 29.0:
                print(f"   除外: {p[1]} 周期 {min(hz):.1f}Hz")
                continue
            slots = {int(c.split("=")[0][1]): c.split("=")[1] for c in p[2:6]}
            r = one_race(p[1])
            if r is None:
                continue
            cell = (setting, kind(slots[3]), kind(slots[4]))
            cells.setdefault(cell, []).append(r)

    print(f"{'設定':8}{'P3(被)':>7}{'P4(押)':>7}{'n':>3}"
          f"{'最接近の羅列[m]':>34}{'P4横移動平均':>12}{'P3lap1壁':>9}")
    for cell in sorted(cells):
        v = cells[cell]
        mins = sorted(round(a, 2) for a, _, _ in v)
        d4 = np.mean([b for _, b, _ in v])
        w = sum(c for _, _, c in v)
        print(f"{cell[0]:8}{cell[1]:>7}{cell[2]:>7}{len(v):3d}"
              f"{str(mins):>34}{d4:12.2f}{w:9d}")
    print("\n基線（09-02 朝・31 レース）: 最接近 1.87±0.11 / P4 横移動 +3.58 / P3 lap1 壁 1.55 件/レース")
    print("読み方: 押す側の効果 = (P4=treat の行) の最接近が 2.17 以上へ／"
          "押される側 = (P3=treat) の P3 lap1 壁と最接近。⚠️ 羅列で分布の形を先に見る。")


if __name__ == "__main__":
    args = sys.argv[1:] or sorted(glob.glob(f"{ROOT}/output/duel4_ab_*.manifest"))
    main(args)
