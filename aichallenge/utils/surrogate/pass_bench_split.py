"""narrow の効果はどちらの層か: 判断層だけ（gate/clearance）／実行層だけ（r_safe_lat）を分けて掃引（相手 2.5 m/s）。"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import pass_bench as P
ARMS = {"base":      ({}, {}),
        "gate_only": ({"pass_gate_need": 1.6, "pass_clearance": 1.5}, {}),
        "mppi_only": ({}, {"r_safe_lat": 1.5}),
        "narrow":    ({"pass_gate_need": 1.6, "pass_clearance": 1.5}, {"r_safe_lat": 1.5})}
agg = {}
for arm, (tset, mset) in ARMS.items():
    for s_ego in (92.0, 180.0, 300.0):
        for seed in (0, 1, 2):
            r = P.run(s_ego, 2.5, tset, mset, seed); ok, tp = P.outcome(r, s_ego, 8.0, 2.5); L = r["ledger"]
            agg.setdefault(arm, []).append((ok, tp, L["wall"], L["rival"], r["v_lt4_sec"]))
print(f"{'腕':10s} {'抜けた':>6s} {'所要 中央':>9s} {'壁/本':>6s} {'接触/本':>7s} {'v<4秒':>6s}")
for arm, v in agg.items():
    tps = [x[1] for x in v if x[1] is not None]
    print(f"{arm:10s} {sum(1 for x in v if x[0])}/{len(v):<4d} {np.median(tps) if tps else float('nan'):9.1f} {np.mean([x[2] for x in v]):6.2f} {np.mean([x[3] for x in v]):7.2f} {np.median([x[4] for x in v]):6.1f}")
