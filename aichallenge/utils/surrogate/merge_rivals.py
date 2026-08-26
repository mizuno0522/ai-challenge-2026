#!/usr/bin/env python3
"""決勝（4 台・NPC なし）用の相手合成: 2 本の bag の相手を 1 つの npz に束ねる。

    python3 merge_rivals.py base.npz extra.npz out.npz --extra-ids d2 --shift 4.0 [--drop-ids d3]

base の自車（グリッド P1）と相手（d2/d3）に、extra の相手（例: 別 bag の速い d2）を **shift 秒遅らせて**足す
（同じ P2 から出るので、遅らせないと発進で重なる。4 秒 ≈ P4 相当の発進差）。
⚠️ 相手同士は反応しない（再生）。合成した相手が互いに重なる区間は起こりうる。決勝の「NPC なし」に合わせるなら
   --drop-ids d3 で低速車を落とす。
"""
import argparse

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("base"); ap.add_argument("extra"); ap.add_argument("out")
    ap.add_argument("--extra-ids", nargs="+", default=["d2"])
    ap.add_argument("--drop-ids", nargs="*", default=[])
    ap.add_argument("--shift", type=float, default=4.0)
    a = ap.parse_args()
    b = dict(np.load(a.base)); e = np.load(a.extra)
    ids_b = list(b["riv_ids"]); ids_e = list(e["riv_ids"])
    keep = [j for j, i in enumerate(ids_b) if i not in a.drop_ids]
    t = b["riv_t"]
    xy = b["riv_xy"][:, keep, :]
    ids = [ids_b[j] for j in keep]
    for eid in a.extra_ids:
        j = ids_e.index(eid)
        te = e["riv_t"] + a.shift
        col = np.full((len(t), 1, 2), np.nan)
        for k in range(2):
            col[:, 0, k] = np.interp(t, te, e["riv_xy"][:, j, k], left=np.nan, right=np.nan)
        xy = np.concatenate([xy, col], axis=1)
        ids.append(f"{eid}x")
    b["riv_xy"] = xy; b["riv_ids"] = np.array(ids)
    np.savez(a.out, **b)
    print(f"{a.out}: rivals {xy.shape} ids {ids} shift {a.shift}s")


if __name__ == "__main__":
    main()
