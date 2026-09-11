"""§119.3 の続き: 「遅い相手だけ門を狭める」(slow_gate) を base / 一律 gate_only と並べる。相手 1.5-4.5。
期待: slow_gate は ≤2.5 で gate_only と同じ・≥3.5 で base と同じ（切替閾 3.0）。"""
import sys, os, numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import pass_bench as P
ARMS = {"base":      ({}, {}),
        "gate_only": ({"pass_gate_need": 1.6, "pass_clearance": 1.5}, {}),
        "slow_gate": ({"slow_gate_rival_mps": 3.0, "slow_pass_gate_need": 1.6, "slow_pass_clearance": 1.5}, {})}
print(f"{'腕':10s} {'相手v':>5s} {'抜けた':>6s} {'所要':>6s} {'壁/本':>6s} {'接触/本':>7s} {'v<4秒':>6s}")
for arm, (tset, mset) in ARMS.items():
    for v_r in (1.5, 2.5, 3.0, 3.5, 4.5):
        v = []
        for s_ego in (92.0, 180.0, 300.0):
            for seed in (0, 1):
                r = P.run(s_ego, v_r, tset, mset, seed); ok, tp = P.outcome(r, s_ego, 8.0, v_r); L = r["ledger"]
                v.append((ok, tp, L["wall"], L["rival"], r["v_lt4_sec"]))
        tps = [x[1] for x in v if x[1] is not None]
        print(f"{arm:10s} {v_r:5.1f} {sum(1 for x in v if x[0])}/{len(v):<4d} {np.median(tps) if tps else float('nan'):6.1f} {np.mean([x[2] for x in v]):6.2f} {np.mean([x[3] for x in v]):7.2f} {np.median([x[4] for x in v]):6.1f}", flush=True)
print(f"=== 完了 {__import__('time').strftime('%H:%M')}")
