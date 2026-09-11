#!/usr/bin/env python3
"""パラメータ最適化（CMA-ES）: サロゲートで戦術/コストの少数パラメータを回す。

    python3 optimize.py --npz run74.npz run77.npz run79.npz --gens 10 --pop 8 --seeds 2 --workers 10 --out opt.jsonl

目的関数（小さいほど良い）= 平均 [ 6周の完走秒（未完走は t_max + 未走行距離/6.9） + 罰: 壁 1 件 15 秒・相手接触 1 件 10 秒 ]
  ⚠️ 罰の重みは「安定が速さより優先」（利用者の方針）で速さより重く置く。
探索するパラメータと範囲（tactics: t_, mppi: m_）— 小さく保つ。転移しやすいのは閾とゲートの類だけ。
"""
import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import race  # noqa: E402

# (name, lo, hi, kind)
SPACE = [
    ("t_pass_gate_need", 1.6, 3.2, "t"),
    ("t_pass_len_min_m", 6.0, 16.0, "t"),
    ("t_pass_clearance", 1.4, 2.1, "t"),
    ("t_trigger_dist", 10.0, 18.0, "t"),
    ("t_stalk_offset", 0.0, 1.0, "t"),
    ("m_w_obs", 10000.0, 60000.0, "m"),
    ("m_r_safe_lat", 1.5, 2.2, "m"),
    ("m_w_cte", 80.0, 300.0, "m"),
]
WALL_COST, RIVAL_COST, V_FULL = 15.0, 10.0, 6.9


def decode(z):
    tset, mset = {}, {}
    for (name, lo, hi, kind), zi in zip(SPACE, z):
        v = lo + (hi - lo) * (0.5 * (np.tanh(zi) + 1.0))
        (tset if kind == "t" else mset)[name[2:]] = float(v)
    return tset, mset


def cost_one(args):
    npz, tset, mset, seed, t_max = args
    r = race(npz, t_max, tset, mset, seed)
    if r["finish_t"] is not None:
        sec = r["finish_t"]
    else:
        sec = t_max + max(0.0, 6.0 - r["laps"]) * 345.0 / V_FULL
    pen = WALL_COST * r["ledger"]["wall"] + RIVAL_COST * r["ledger"]["rival"] + r["ledger"]["reset_sec"]
    return sec + pen, r["laps"], r["ledger"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", nargs="+", required=True)
    ap.add_argument("--gens", type=int, default=8)
    ap.add_argument("--pop", type=int, default=8)
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--t-max", type=float, default=330.0)
    ap.add_argument("--out", default="opt.jsonl")
    a = ap.parse_args()
    import cma
    es = cma.CMAEvolutionStrategy(np.zeros(len(SPACE)), 0.6, {"popsize": a.pop, "seed": 1, "verbose": -9})
    pool = mp.Pool(a.workers)
    with open(a.out, "a") as fo:
        for g in range(a.gens):
            Z = es.ask()
            jobs, owner = [], []
            for i, z in enumerate(Z):
                tset, mset = decode(z)
                for npz in a.npz:
                    for sd in range(a.seeds):
                        jobs.append((npz, tset, mset, sd, a.t_max)); owner.append(i)
            res = pool.map(cost_one, jobs)
            f = np.zeros(len(Z)); n = np.zeros(len(Z))
            for o, (c, _, _) in zip(owner, res):
                f[o] += c; n[o] += 1
            f = f / n
            es.tell(Z, list(f))
            best = int(np.argmin(f))
            tset, mset = decode(Z[best])
            rec = dict(gen=g, best=float(f[best]), mean=float(f.mean()), tset=tset, mset=mset,
                       details=[(jobs[k][0], res[k][1], res[k][2]) for k in range(len(jobs)) if owner[k] == best])
            fo.write(json.dumps(rec, ensure_ascii=False) + "\n"); fo.flush()
            print(f"gen {g}: best {f[best]:.1f} mean {f.mean():.1f} {tset} {mset}", flush=True)
    pool.close()


if __name__ == "__main__":
    main()
