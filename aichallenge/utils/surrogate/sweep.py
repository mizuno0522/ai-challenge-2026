#!/usr/bin/env python3
"""設定の掃引を同じ npz・同じ seed で回して並べる（A/B の代わり・雑音は seed で振る）。

    python3 sweep.py --npz run74.npz run77.npz run79.npz --seeds 0 1 \
        --arm base --arm "pass_len_min_m=15" --arm "pass_gate_hold=true" --workers 10 --out sweep.jsonl

腕は "k=v,k=v"（TacticsConfig）。MPPI 側は "m:k=v"。
出力: 腕ごとに npz×seed の行と平均（完走秒・周回・壁・相手接触・詰み・v<4・着手数・継続落ち）。
"""
import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import race  # noqa: E402


def parse_arm(s):
    tset, mset = {}, {}
    if s == "base":
        return tset, mset
    for kv in s.split(","):
        k, v = kv.split("=", 1)
        if k == "line":                     # 'line=s:d;s:d' は ';' 区切りなので ',' 分割の影響を受けない
            tset["line"] = v; continue
        if k in ("commit_ban_s", "hold_ban_s"):   # 帯の区切りは ',' なので腕では ';' で書き、ここで戻す
            tset[k] = v.replace(";", ","); continue
        try:
            v = json.loads(v)
        except json.JSONDecodeError:
            pass
        if k.startswith("m:"):
            mset[k[2:]] = v
        else:
            tset[k] = v
    return tset, mset


def one(args):
    arm, npz, seed, t_max = args
    tset, mset = parse_arm(arm)
    r = race(npz, t_max, tset, mset, seed)
    ev = r["events"]
    return dict(arm=arm, npz=Path(npz).stem, seed=seed, finish=r["finish_t"], laps=r["laps"],
                position=r.get("position"), rival_laps=r.get("rival_laps"), gap_p2_m=r.get("gap_p2_m"), lap_times=r.get("lap_times"),
                best_lap=min(r.get("lap_times") or [999]),
                v_lt4=r["v_lt4_sec"], v_lt1=r["v_lt1_sec"], **r["ledger"],
                commits=sum(e[2] == "commit" for e in ev), holds=sum(e[2] == "hold" for e in ev),
                near=sum(e[2] == "hold" and "近傍" in e[3] for e in ev),
                wall_s=[e[1] for e in ev if e[2] == "wall"], rival_s=[e[1] for e in ev if e[2] == "rival"],
                commit_s=[e[1] for e in ev if e[2] == "commit"], hold_s=[e[1] for e in ev if e[2] == "hold"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", nargs="+", required=True)
    ap.add_argument("--seeds", nargs="+", type=int, default=[0])
    ap.add_argument("--arm", action="append", required=True)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--t-max", type=float, default=330.0)
    ap.add_argument("--out", default="sweep.jsonl")
    a = ap.parse_args()
    jobs = [(arm, npz, sd, a.t_max) for arm in a.arm for npz in a.npz for sd in a.seeds]
    with mp.Pool(a.workers) as pool:
        rows = pool.map(one, jobs)
    with open(a.out, "a") as fo:
        for r in rows:
            fo.write(json.dumps(r, ensure_ascii=False) + "\n")
    print(f"{'arm':28s} {'npz':6s} sd  finish   laps  wall riv stk  v<4    v<1   commit hold  wall@s / rival@s")
    for arm in a.arm:
        sub = [r for r in rows if r["arm"] == arm]
        for r in sub:
            fin = f"{r['finish']:6.1f}" if r["finish"] else "  DNF "
            print(f"{arm:28s} {r['npz']:6s} {r['seed']:2d}  {fin}  {r['laps']:5.2f} P{r.get('position') or '?'} {(r.get('gap_p2_m') or 0):+6.1f}m best{r.get('best_lap',0):5.1f} {r['wall']:3d} {r['rival']:3d} {r['stuck']:3d} "
                  f"{r['v_lt4']:6.1f} {r['v_lt1']:6.1f}  {r['commits']:4d} {r['holds']:4d}  near{r.get('near',0)}  {r['wall_s']} / {r['rival_s']}")
        fin = [r["finish"] if r["finish"] else a.t_max + (6 - r["laps"]) * 50 for r in sub]
        print(f"{'  mean':28s} {'':6s}     {np.mean(fin):6.1f}  {np.mean([r['laps'] for r in sub]):5.2f} best_lap {np.mean([r.get('best_lap',0) for r in sub]):5.1f} "
              f"{np.mean([r['wall'] for r in sub]):3.1f} {np.mean([r['rival'] for r in sub]):3.1f} {np.mean([r['stuck'] for r in sub]):3.1f} "
              f"{np.mean([r['v_lt4'] for r in sub]):6.1f} {np.mean([r['v_lt1'] for r in sub]):6.1f}  "
              f"{np.mean([r['commits'] for r in sub]):4.1f} {np.mean([r['holds'] for r in sub]):4.1f}")
        print()


if __name__ == "__main__":
    main()
