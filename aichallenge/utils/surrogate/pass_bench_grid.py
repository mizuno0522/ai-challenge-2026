"""gate の狭め方の強さ × 相手速度 の格子（サロゲート）。②の事前登録に「効く相手速度の範囲」と「強さの上限」を書くため。"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import pass_bench as P
ARMS = {"base": {}, "g1.75": {"pass_gate_need": 1.75, "pass_clearance": 1.6},
        "g1.6": {"pass_gate_need": 1.6, "pass_clearance": 1.5}, "g1.45": {"pass_gate_need": 1.45, "pass_clearance": 1.4}}
print(f"{'腕':6s} {'相手v':>5s} {'抜けた':>6s} {'所要':>6s} {'壁/本':>6s} {'接触/本':>7s}")
for arm, tset in ARMS.items():
    for v_r in (1.5, 2.5, 3.5, 4.5):
        v = []
        for s_ego in (92.0, 180.0, 300.0):
            for seed in (0, 1):
                r = P.run(s_ego, v_r, tset, {}, seed); ok, tp = P.outcome(r, s_ego, 8.0, v_r); L = r["ledger"]
                v.append((ok, tp, L["wall"], L["rival"]))
        tps = [x[1] for x in v if x[1] is not None]
        print(f"{arm:6s} {v_r:5.1f} {sum(1 for x in v if x[0])}/{len(v):<4d} {np.median(tps) if tps else float('nan'):6.1f} {np.mean([x[2] for x in v]):6.2f} {np.mean([x[3] for x in v]):7.2f}")
