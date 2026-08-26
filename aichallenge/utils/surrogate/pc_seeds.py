#!/usr/bin/env python3
"""陽性対照を seed で束ねる: 失点の直前の bag 状態から N seed 回して「その帯で壁/接触になる割合」を出す。

    python3 pc_seeds.py <run.npz> <start_t> <t_max> <s_lo> <s_hi> [--seeds 10] [--tset k=v ...] [--workers 10]
"""
import argparse
import multiprocessing as mp
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import race, _kv  # noqa: E402


def one(a):
    npz, start_t, t_max, tset, seed = a
    r = race(npz, t_max, tset, {}, seed, start_t=start_t)
    return seed, r["events"], r["laps"], r["v_lt4_sec"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz"); ap.add_argument("start_t", type=float); ap.add_argument("t_max", type=float)
    ap.add_argument("s_lo", type=float); ap.add_argument("s_hi", type=float)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--tset", nargs="*")
    ap.add_argument("--workers", type=int, default=10)
    a = ap.parse_args()
    tset = _kv(a.tset)
    with mp.Pool(a.workers) as pool:
        rows = pool.map(one, [(a.npz, a.start_t, a.t_max, tset, sd) for sd in range(a.seeds)])
    hit = 0
    for seed, ev, laps, v4 in rows:
        band = [e for e in ev if e[2] in ("wall", "rival", "stuck") and a.s_lo <= e[1] <= a.s_hi]
        anyw = [e for e in ev if e[2] in ("wall", "rival", "stuck")]
        hit += bool(band)
        print(f"seed {seed}: laps {laps:.3f} v<4 {v4:5.1f}  帯内 {[(e[0], e[1], e[2]) for e in band]}  帯外 {[(e[0], e[1], e[2]) for e in anyw if e not in band]}")
    print(f"帯 s={a.s_lo:.0f}-{a.s_hi:.0f} で失点した seed: {hit}/{a.seeds}   tset={tset}")


if __name__ == "__main__":
    main()
