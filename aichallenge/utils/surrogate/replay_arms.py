#!/usr/bin/env python3
"""記録した実軌跡の上で戦術層だけを腕ごとに再生し、着手（COMMIT）と継続落ち（HOLD）の s を並べる。
ピアの代理指標（|lat|>0.95）の代わりに本物の状態機械で「どの着手が消えるか／どこで畳むか」を出す。

    python3 replay_arms.py --npz run74.npz run77.npz run79.npz --arm base --arm pass_len_min_m=15 --arm pass_gate_hold=true
"""
import argparse
import multiprocessing as mp
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import replay  # noqa: E402
from sweep import parse_arm  # noqa: E402


def one(a):
    arm, npz = a
    tset, _ = parse_arm(arm)
    rows = replay(npz, tset)
    return arm, Path(npz).stem, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", nargs="+", required=True)
    ap.add_argument("--arm", action="append", required=True)
    ap.add_argument("--race-end", type=float, default=None, help="この bag 秒以降は無視（既定: npz の終端）")
    a = ap.parse_args()
    with mp.Pool(min(9, len(a.arm) * len(a.npz))) as pool:
        res = pool.map(one, [(arm, npz) for arm in a.arm for npz in a.npz])
    side_re = re.compile(r"side=([+-]?\d+)")
    for arm, run, rows in res:
        commits = [(t, s, side_re.search(cl).group(1) if side_re.search(cl) else "?") for t, s, k, cl in rows if k == "COMMIT"]
        holds = [(t, s) for t, s, k, cl in rows if k == "HOLD"]
        print(f"{arm:22s} {run}: 着手 {len(commits):2d} {[(round(t), int(s), sd) for t, s, sd in commits]}")
        if holds:
            print(f"{'':22s} {run}: 継続落ち {len(holds):2d} {[(round(t), int(s)) for t, s in holds]}")


if __name__ == "__main__":
    main()
