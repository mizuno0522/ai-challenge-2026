"""マイクロ土俵（pass_micro.sh）の判定: 試行ごとに「抜けたか・何秒で・壁の罰」を出し、腕×場所で ABBA 対にする（09-11）。
相手 s = s_ego + GAP + v_r·t（合成ゴースト・レース開始を t=0）。自車 s は 🏁ego の xy を参照線に射影。
使い方: python3 pass_micro_report.py output/pass_micro.manifest [--gap 8]
"""
import collections, json, os, re, statistics as st, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
l = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1); S, X, Y = l[:, 0], l[:, 1], l[:, 2]; TOT = float(S[-1])
EGO = re.compile(r"\[(\d{10}\.\d+)\].*🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=[-+\d.]+ v=([-+\d.]+)")
def s_of(x, y): return float(S[int(np.argmin((X - x) ** 2 + (Y - y) ** 2))])
def trial(run, s_ego, v_r, gap):
    log = f"output/{run}/d1/autoware.log"
    if not os.path.exists(log): return None
    e = [(float(a), float(b), float(c), float(d)) for a, b, c, d in EGO.findall(open(log, errors="ignore").read())]
    if len(e) < 5: return None
    go = [z[0] for z in e if z[3] > 0.5]; t0 = go[0] if go else e[0][0]
    passed, tp, vmin = False, None, 99.0
    for t, x, y, v in e:
        if t < t0: continue
        se = s_of(x, y); sr = (s_ego + gap + v_r * (t - t0)) % TOT
        d = (se - sr + TOT / 2) % TOT - TOT / 2
        if d > 4.0 and not passed: passed, tp = True, t - t0
        if -4.0 < d < 4.0: vmin = min(vmin, v)
    wall = 0.0
    for c in (f"output/{run}/d1-result-details.json", f"output/{run}/d1/result-summary.json"):
        if os.path.exists(c):
            dd = json.load(open(c)); vv = dd["vehicles"][0] if isinstance(dd.get("vehicles"), list) and dd["vehicles"] else dd
            wall = ((vv.get("penalty_by_kind") or {}).get("wall") or {}).get("total_seconds", 0.0); break
    return {"passed": passed, "t": tp, "vmin": vmin if vmin < 99 else None, "wall": wall}
def main(man, gap):
    rows = []
    for line in open(man):
        f = line.split()
        if len(f) < 4: continue
        r = trial(f[1], float(f[2]), float(f[3]), gap)
        if r: rows.append((f[0], float(f[2]), r))
    arms = sorted({a for a, _, _ in rows}); locs = sorted({s for _, s, _ in rows})
    print(f"試行 {len(rows)} / 腕 {arms} / 場所 {locs}")
    print(f"\n{'腕':8s} {'s':>5s} {'n':>3s} {'抜けた':>6s} {'所要 中央':>9s} {'並走中 v':>8s} {'壁罰秒':>7s}")
    for a in arms:
        for s in locs + ["all"]:
            v = [r for aa, ss, r in rows if aa == a and (s == "all" or ss == s)]
            if not v: continue
            tps = [r["t"] for r in v if r["t"] is not None]; vm = [r["vmin"] for r in v if r["vmin"] is not None]
            print(f"{a:8s} {str(s):>5s} {len(v):3d} {sum(r['passed'] for r in v)/len(v):6.0%} {st.median(tps) if tps else float('nan'):9.1f} "
                  f"{st.median(vm) if vm else float('nan'):8.1f} {st.median([r['wall'] for r in v]):7.1f}")
    if len(arms) == 2:
        a, b = arms
        pa = [r for aa, _, r in rows if aa == a]; pb = [r for aa, _, r in rows if aa == b]
        print(f"\n★{b} − {a}: 抜けた率 {sum(r['passed'] for r in pb)/len(pb) - sum(r['passed'] for r in pa)/len(pa):+.0%}  壁罰秒/試行 {st.mean([r['wall'] for r in pb]) - st.mean([r['wall'] for r in pa]):+.1f}")
if __name__ == "__main__":
    gap = 8.0
    if "--gap" in sys.argv: gap = float(sys.argv[sys.argv.index("--gap") + 1])
    main(sys.argv[1], gap)
