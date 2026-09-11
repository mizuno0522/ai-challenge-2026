"""挑戦版 F1 候補（gate 1.75/clear 1.6・ay_max 8・v_max 8）をサロゲートで: 雨想定の低速交通（相手 2.5/3.5）で base 系と比べる。"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import pass_bench as P
ARMS = {"base":          ({}, {}),
        "base+rain":     ({}, {"ay_max": 8.0, "v_max": 8.0}),
        "mid":           ({"pass_gate_need": 1.75, "pass_clearance": 1.6}, {}),
        "mid+rain(挑戦)": ({"pass_gate_need": 1.75, "pass_clearance": 1.6}, {"ay_max": 8.0, "v_max": 8.0}),
        "g1.6+rain":     ({"pass_gate_need": 1.6, "pass_clearance": 1.5}, {"ay_max": 8.0, "v_max": 8.0})}
print(f"{'腕':14s} {'相手v':>5s} {'抜けた':>6s} {'所要':>6s} {'壁/本':>6s} {'接触/本':>7s} {'v<4秒':>6s}")
for arm, (tset, mset) in ARMS.items():
    for v_r in (2.5, 3.5):
        v = []
        for s_ego in (92.0, 180.0, 300.0):
            for seed in (0, 1):
                r = P.run(s_ego, v_r, tset, mset, seed); ok, tp = P.outcome(r, s_ego, 8.0, v_r); L = r["ledger"]
                v.append((ok, tp, L["wall"], L["rival"], r["v_lt4_sec"]))
        tps = [x[1] for x in v if x[1] is not None]
        print(f"{arm:14s} {v_r:5.1f} {sum(1 for x in v if x[0])}/{len(v):<4d} {np.median(tps) if tps else float('nan'):6.1f} {np.mean([x[2] for x in v]):6.2f} {np.mean([x[3] for x in v]):7.2f} {np.median([x[4] for x in v]):6.1f}")
