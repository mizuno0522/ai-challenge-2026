#!/usr/bin/env python3
"""加速施策①: 区間 bench。全周（330 秒）を回さず、bag から「失点が起きた直前」の窓と発進窓だけを回す。

    python3 bench_windows.py --npz run74.npz run77.npz ... --seeds 0 1 2 --arm base --arm "pass_gate_hold=true" [--win 40] [--pre 20]

窓の作り方: bag の自車 v<3 が 2 秒以上続いたエピソード（グリッド待ちの t<8 は除く）の開始 −pre 秒から win 秒。＋発進窓 0-60 秒。
指標: 窓ごとの進行距離 [m]（多いほど良い）・壁・接触。腕の比較は同じ (npz, 窓, seed) で対にする。
出力: 腕ごとの平均と、全周 bench との「向き一致」を後で突き合わせるための jsonl。
"""
import argparse
import json
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import race  # noqa: E402
from sweep import parse_arm  # noqa: E402


def windows_of(npz, pre, win):
    d = np.load(npz)
    T = d["ego_t"]; V = d["ego_v"]
    m = V < 3.0
    out = [("start", None, 60.0)]
    i = 0
    while i < len(m):
        if m[i]:
            j = i
            while j < len(m) and m[j]:
                j += 1
            if T[j - 1] - T[i] >= 2.0 and T[i] > 8.0:
                out.append((f"ep{T[i]:.0f}", max(0.0, float(T[i]) - pre), win))
            i = j
        else:
            i += 1
    return out


def one(a):
    arm, npz, name, start_t, t_max, seed = a
    tset, mset = parse_arm(arm)
    t0 = time.time()
    r = race(npz, t_max, tset, mset, seed, start_t=start_t)
    ev = r["events"]
    return dict(arm=arm, npz=Path(npz).stem, win=name, seed=seed, laps=r["laps"], prog_m=round(r["laps"] * 345.0, 1),
                wall=r["ledger"]["wall"], rival=r["ledger"]["rival"], stuck=r["ledger"]["stuck"], pin_sec=round(r["ledger"]["pin_sec"], 1), v_lt4=r["v_lt4_sec"], sec=round(time.time() - t0, 1),
                wall_s=[e[1] for e in ev if e[2] == "wall"], rival_s=[e[1] for e in ev if e[2] == "rival"],
                commit_s=[e[1] for e in ev if e[2] == "commit"],
                sep_median=r.get("sep_median"), sep_lt185=r.get("sep_lt185"), sep_n=r.get("sep_n", 0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", nargs="+", required=True)
    ap.add_argument("--seeds", nargs="+", type=int, default=[0])
    ap.add_argument("--arm", action="append", required=True)
    ap.add_argument("--win", type=float, default=40.0)
    ap.add_argument("--pre", type=float, default=20.0)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--out", default="bench_windows.jsonl")
    ap.add_argument("--only", default="", help="窓名をカンマ区切りで限定（例 run75:ep275,run86:ep169）。'run:win' 形式")
    a = ap.parse_args()
    only = {tuple(x.split(":")) for x in a.only.split(",") if x}
    jobs = []
    for npz in a.npz:
        for name, st, tm in windows_of(npz, a.pre, a.win):
            if only and (Path(npz).stem, name) not in only:
                continue
            for arm in a.arm:
                for sd in a.seeds:
                    jobs.append((arm, npz, name, st, tm, sd))
    print(f"jobs {len(jobs)}（窓 {len(jobs)//len(a.arm)//len(a.seeds)}）")
    t0 = time.time()
    with mp.Pool(a.workers) as pool:
        rows = pool.map(one, jobs)
    wall = time.time() - t0
    with open(a.out, "a") as fo:
        for r in rows:
            fo.write(json.dumps(r, ensure_ascii=False) + "\n")
    print(f"壁時計 {wall:.0f}s  1本平均 {np.mean([r['sec'] for r in rows]):.1f}s")
    key = lambda r: (r["npz"], r["win"], r["seed"])
    A = a.arm[0]
    base = {key(r): r for r in rows if r["arm"] == A}
    for arm in a.arm:
        sub = [r for r in rows if r["arm"] == arm]
        seps = [r["sep_median"] for r in sub if r.get("sep_median") is not None]
        lt = [r["sep_lt185"] for r in sub if r.get("sep_lt185") is not None]
        print(f"{arm:40s} 進行 {np.mean([r['prog_m'] for r in sub]):6.1f}m  壁 {np.mean([r['wall'] for r in sub]):.2f}  接触 {np.mean([r['rival'] for r in sub]):.2f}  v<4 {np.mean([r['v_lt4'] for r in sub]):5.1f}  着手 {np.mean([len(r['commit_s']) for r in sub]):.1f}  分離中央 {np.median(seps) if seps else float('nan'):.2f} (<1.85 {np.mean(lt) if lt else float('nan'):.0%}, n={len(seps)})")
        if arm != A:
            d = [r["prog_m"] - base[key(r)]["prog_m"] for r in sub if key(r) in base]
            dw = [r["wall"] - base[key(r)]["wall"] for r in sub if key(r) in base]
            print(f"{'':40s} ペア差 進行 {np.mean(d):+.1f}m (sd {np.std(d, ddof=1):.1f}, n {len(d)})  壁 {np.mean(dw):+.2f}")


if __name__ == "__main__":
    main()
