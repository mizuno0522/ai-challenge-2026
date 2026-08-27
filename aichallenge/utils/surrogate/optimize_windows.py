#!/usr/bin/env python3
"""CMA-ES × 区間 bench: 目的関数 = 窓あたりの進行[m] − 壁×15m − 接触×10m（大きいほど良い・最小化には符号反転）。
共通乱数（同じ窓・同じ seed）で候補を比べる。1 世代 = pop × 窓数 本（1 本 ≈9 秒）。

    python3 optimize_windows.py --npz run74.npz ... --gens 6 --pop 8 --workers 10 --out opt_windows.jsonl
"""
import argparse
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from surrogate import race  # noqa: E402
from bench_windows import windows_of  # noqa: E402

SPACES = {
    # 着手・楕円系（08-27 午前: 平坦）
    "gate": ([("t_pass_gate_need", 1.6, 3.2), ("t_pass_clearance", 1.4, 2.1), ("t_max_offset", 1.7, 2.5),
              ("t_trigger_dist", 10.0, 18.0), ("m_w_obs", 10000.0, 60000.0), ("m_r_safe_lat", 1.5, 2.2)],
             dict(t_pass_gate_need=2.5, t_pass_clearance=1.7, t_max_offset=2.5, t_trigger_dist=14.0, m_w_obs=30000.0, m_r_safe_lat=1.8)),
    # 交通に捕まらない側（追従 ACC・先読み・前進報酬）
    "traffic": ([("t_min_gap", 2.0, 4.5), ("t_time_gap", 0.2, 0.9), ("t_gap_kp", 0.4, 1.5), ("t_stalk_offset", 0.0, 1.0),
                 ("t_lookahead", 19.0, 26.0), ("m_w_prog", 0.5, 3.0)],
                dict(t_min_gap=3.0, t_time_gap=0.45, t_gap_kp=0.8, t_stalk_offset=0.8, t_lookahead=20.0, m_w_prog=1.0)),
}
# 走行線: s=70 の入替わり帯の節点（左が正・±1.2m）。decode で 'line=s:d;...' に畳む
# 節点ごとの実行可能域（左が正・足切り 0.85 を守れる上限から 0.1-0.2 の安全代を引いた値・ピアの地図計算）
SPACES["line70"] = ([("l_56", -4.0, 1.0), ("l_62", -4.0, 1.0), ("l_68", -2.8, 2.8),
                     ("l_74", -0.9, 4.0), ("l_80", -2.4, 2.4), ("l_86", -4.0, 1.0)],
                    {f"l_{sk}": 0.0 for sk in (56, 62, 68, 74, 80, 86)})
SPACES["line3"] = ([(f"l_{sk}", -1.2, 1.2) for sk in (56, 64, 72, 80, 262, 270, 278, 330, 338, 346)],
                   {f"l_{sk}": 0.0 for sk in (56, 64, 72, 80, 262, 270, 278, 330, 338, 346)})

def _line_space(knots, cap=2.8, safe=1.15):
    """節点の実行可能域を地図（base の ub/lb）から出す: [lb+safe, ub−safe] を ±cap で切る（左が正）。"""
    import numpy as np
    from mppi_overtake_iso import load_ref
    ref = load_ref(); sp = []
    for sk in knots:
        i = int(np.argmin(np.abs(ref.s - sk)))
        sp.append((f"l_{sk}", max(float(ref.lb[i]) + safe, -cap), min(float(ref.ub[i]) - safe, cap)))
    return (sp, {f"l_{sk}": 0.0 for sk in knots})


# 帯を広げた版（ピア案: 境界の d'' を緩める）。節点 44-98 の 10 点
SPACES["line70w"] = _line_space((44, 50, 56, 62, 68, 74, 80, 86, 92, 98))
# 発進〜1 周目の線（d3 パスは s=55-61 で完了・悪い枝は s=32-71 で決まる。線は毎周通るので全窓が目的関数）
# ⚠️ 節点は s=14 から: 自車の開始姿勢は線を動かしても動かないので、s≈0-10 をずらすと「線と無関係に」横ずれの
#    戻り時間を払う（ピア指摘）。帯外の 0 節点が s=0/6 に敷かれるので開始点の cte は 0 のまま。
SPACES["lineStart"] = _line_space((14, 20, 26, 32, 38, 44, 50), cap=2.0)
# 残り 2 つの入替わり帯（s=261-276・333-343）
SPACES["lineBands"] = _line_space((250, 256, 262, 268, 274, 280, 286, 322, 328, 334, 340, 346, 352), cap=2.0)
SPACE, DEFAULTS = SPACES["gate"]
WALL_M, RIVAL_M = 15.0, 10.0


def decode(z):
    tset, mset = {}, {}
    knots = []
    for (name, lo, hi), zi in zip(SPACE, z):
        v = lo + (hi - lo) * (0.5 * (np.tanh(zi) + 1.0))
        if name.startswith("l_"):
            knots.append((float(name[2:]), round(float(v), 2)))
        else:
            (tset if name.startswith("t_") else mset)[name[2:]] = float(v)
    if knots:
        # 帯の外は 0 に戻す節点を足す（帯の端の ±6m）
        ss = sorted(k[0] for k in knots)
        extra = [(ss[0] - 6.0, 0.0), (ss[-1] + 6.0, 0.0)]
        tset["line"] = ";".join(f"{a}:{b}" for a, b in sorted(knots + extra))
    return tset, mset


def encode(vals):
    z = []
    for name, lo, hi in SPACE:
        u = (vals[name] - lo) / (hi - lo)
        u = min(max(u, 0.02), 0.98)
        z.append(np.arctanh(2 * u - 1))
    return np.array(z)


def one(a):
    npz, start_t, t_max, tset, mset, seed = a
    r = race(npz, t_max, tset, mset, seed, start_t=start_t)
    return (r["laps"] * 345.0 - WALL_M * r["ledger"]["wall"] - RIVAL_M * r["ledger"]["rival"],
            r["laps"] * 345.0, r["ledger"]["wall"], r["ledger"]["rival"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", nargs="+", required=True)
    ap.add_argument("--gens", type=int, default=6)
    ap.add_argument("--pop", type=int, default=8)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--out", default="opt_windows.jsonl")
    ap.add_argument("--space", default="gate", choices=list(SPACES))
    a = ap.parse_args()
    global SPACE, DEFAULTS
    SPACE, DEFAULTS = SPACES[a.space]
    import cma
    wins = [(npz, st, tm) for npz in a.npz for (_, st, tm) in windows_of(npz, 20.0, 40.0)]
    from mppi_overtake_iso import load_ref
    base_ref = load_ref()
    try:
        from band_coverage import coverage_ref, line_margin
        print("既定の帯保持率", coverage_ref(base_ref), "線の余裕", round(float(line_margin(base_ref.ub, base_ref.lb)), 2), flush=True)
    except Exception as e:
        print("band_coverage 不可:", e, flush=True)
    print(f"窓 {len(wins)}  1世代 {a.pop * len(wins)} 本", flush=True)
    es = cma.CMAEvolutionStrategy(encode(DEFAULTS), 0.5, {"popsize": a.pop, "seed": 1, "verbose": -9})
    pool = mp.Pool(a.workers)
    # 基準（既定）を先に 1 回
    base = np.mean([v[0] for v in pool.map(one, [(npz, st, tm, {}, {}, a.seed) for npz, st, tm in wins])])
    print(f"既定: {base:.1f} m/窓", flush=True)
    with open(a.out, "a") as fo:
        fo.write(json.dumps(dict(gen=-1, score=float(base), tset={}, mset={}), ensure_ascii=False) + "\n"); fo.flush()
        for g in range(a.gens):
            Z = es.ask()
            jobs, owner = [], []
            screened = {}   # 走行線の個体: 地図で先に足切り（壁に寄った線・保持率が下がる線は bench に出さない）
            for i, z in enumerate(Z):
                tset, mset = decode(z)
                if "line" in tset:
                    from line_variant import shifted_ref, load_knots
                    from band_coverage import coverage_ref, line_margin
                    r2 = shifted_ref(base_ref, load_knots(tset["line"]))
                    cov = coverage_ref(r2); mg = float(line_margin(r2.ub, r2.lb))
                    screened[i] = dict(cov=cov, margin=mg)
                    if mg < 0.85:
                        screened[i]["pen"] = -300.0 - 100.0 * (0.85 - mg)   # 違反量に比例（順位に方向が入る）
                        continue        # 自車半幅 0.65 + 余白 0.2 を割る線は捨てる（bench 不要）
                for npz, st, tm in wins:
                    jobs.append((npz, st, tm, tset, mset, a.seed)); owner.append(i)
            res = pool.map(one, jobs) if jobs else []
            f = np.full(len(Z), -1e9); n = np.zeros(len(Z)); per = {i: [] for i in range(len(Z))}
            for o, v in zip(owner, res):
                if n[o] == 0: f[o] = 0.0
                f[o] += v[0]; n[o] += 1; per[o].append([round(v[1], 1), v[2], v[3]])
            f = np.where(n > 0, f / np.maximum(n, 1), -300.0)
            for i, sc in screened.items():
                if "pen" in sc: f[i] = sc["pen"]
            es.tell(Z, list(-f))
            best = int(np.argmax(f))
            tset, mset = decode(Z[best])
            rec = dict(gen=g, best=float(f[best]), mean=float(f[n > 0].mean()) if (n > 0).any() else None, base=float(base), tset=tset, mset=mset,
                       screen=screened.get(best), n_screened_out=int((n == 0).sum()),
                       individuals=[dict(i=i, score=float(f[i]), tset=decode(Z[i])[0], screen=screened.get(i), wins=per[i])
                                    for i in range(len(Z))])   # 個体ごと（保持率 対 進行の散布を後で読む）
            fo.write(json.dumps(rec, ensure_ascii=False) + "\n"); fo.flush()
            print(f"gen {g}: best {f[best]:.1f} mean {rec['mean']} (既定 {base:.1f}) 足切り {rec['n_screened_out']}  {tset} {mset}  {screened.get(best)}", flush=True)
    pool.close()


if __name__ == "__main__":
    main()
