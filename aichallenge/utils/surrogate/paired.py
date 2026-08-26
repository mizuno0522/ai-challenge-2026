#!/usr/bin/env python3
"""sweep.jsonl の 2 腕を (npz, seed) で対にして差の統計を出す。

    python3 paired.py sweep.jsonl base "pass_gate_hold=true"
"""
import json
import sys

import numpy as np


def fin(r, t_max=330.0):
    return r["finish"] if r["finish"] else t_max + (6 - r["laps"]) * 50


def main():
    path, a_arm, b_arm = sys.argv[1], sys.argv[2], sys.argv[3]
    rows = [json.loads(l) for l in open(path)]
    key = lambda r: (r["npz"], r["seed"])
    A = {key(r): r for r in rows if r["arm"] == a_arm}
    B = {key(r): r for r in rows if r["arm"] == b_arm}
    ks = sorted(k for k in A if k in B)
    d = np.array([fin(B[k]) - fin(A[k]) for k in ks])
    dw = np.array([B[k]["wall"] - A[k]["wall"] for k in ks])
    dr = np.array([B[k]["rival"] - A[k]["rival"] for k in ks])
    dv = np.array([B[k]["v_lt4"] - A[k]["v_lt4"] for k in ks])
    print(f"pairs {len(ks)}  完走秒差(B−A) mean {d.mean():+.1f} sd {d.std(ddof=1):.1f} SE {d.std(ddof=1)/np.sqrt(len(d)):.1f}  "
          f"B勝ち {int((d<0).sum())}/引分 {int((d==0).sum())}/負け {int((d>0).sum())}")
    print(f"壁差 {dw.mean():+.2f}（減 {int((dw<0).sum())}/増 {int((dw>0).sum())}）  接触差 {dr.mean():+.2f}（減 {int((dr<0).sum())}/増 {int((dr>0).sum())}）  v<4差 {dv.mean():+.1f}s")
    for k in ks:
        a, b = A[k], B[k]
        print(f"  {k[0]} s{k[1]}: {fin(a):6.1f}->{fin(b):6.1f}  wall {a['wall']}->{b['wall']} riv {a['rival']}->{b['rival']} "
              f"v<4 {a['v_lt4']:5.1f}->{b['v_lt4']:5.1f} holds {b['holds']}")


if __name__ == "__main__":
    main()
