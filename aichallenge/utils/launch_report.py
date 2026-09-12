"""発進の絶対量をスロット別に測る（§129.3・ゼロサムでない読み方）。
① 発進（v>0.5 の最初）から s=100 m 到達までの秒 ② lap1 秒 ③ 発進 20 秒内の罰（crash/wall）④ ブースト 1 発目の時刻と速度。
使い方: python3 launch_report.py output/duel4_fl48.manifest [base,baser,fl,flr]
"""
import json, os, re, statistics as st, sys, collections
from math import comb
import numpy as np
S = "/home/mizuno/aichallenge-racingkart"
ENV = f"{S}/aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/traj_mincurv_t48.csv"
L = np.loadtxt(ENV, delimiter=",", skiprows=1); TS_, TX, TY = L[:, 0], L[:, 1], L[:, 2]
TS = re.compile(r"\[(\d{10}\.\d+)\]"); EGO = re.compile(r"🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=[-+\d.]+ v=([-+\d.]+)")
BOOST = re.compile(r"Boost triggered at s=(\d+)m.*v=([\d.]+)m/s")
def sign(d):
    p = sum(1 for x in d if x > 0); n = sum(1 for x in d if x < 0); m = p + n; k = min(p, n)
    return p, n, (min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m) if m else 1.0)
def car(run, d):
    log = f"{S}/output/{run}/{d}/autoware.log"; det = f"{S}/output/{run}/{d}-result-details.json"
    if not (os.path.exists(log) and os.path.exists(det)): return None
    t0 = None; t100 = None; boost = None; boost_abs = None
    for line in open(log, errors="ignore"):
        m = TS.search(line)
        if not m: continue
        t = float(m.group(1)); e = EGO.search(line)
        if e:
            v = float(e.group(3))
            if t0 is None and v > 0.5: t0 = t
            if t0 is not None and t100 is None:
                s = float(TS_[int(np.argmin((TX - float(e.group(1))) ** 2 + (TY - float(e.group(2))) ** 2))])
                if 100.0 <= s < 200.0: t100 = t - t0
        b = BOOST.search(line)
        if b and boost_abs is None: boost_abs = (t, float(b.group(2)))   # ★t0 より前（静止からの発火）も拾う
    if boost_abs is not None: boost = (round(boost_abs[0] - (t0 if t0 is not None else boost_abs[0]), 1), boost_abs[1])
    j = json.load(open(det)); ev = j.get("penalty_events") or []
    lap1 = (j.get("laps") or [None])[0]
    early = sum(1 for x in ev if x.get("race_time", 1e9) <= 20.0 and x.get("kind") in ("crash", "wall"))
    return dict(t100=t100, lap1=lap1, early=early, boost=boost, tot=j.get("total_lap_time"), fin=j.get("finished"))
def main(man, arms):
    rows = collections.defaultdict(list); races = []
    for line in open(man):
        f = line.rstrip("\n").split("\t")
        if len(f) < 7: continue
        run = f[1]; am = {c.split("=")[0]: c.split("=")[1] for c in f[2:6]}
        hz = [float(x) for x in f[6].replace("hz=", "").split() if x not in ("?", "")]
        if hz and min(hz) < 29.5: continue
        r = {}
        for d, a in am.items():
            c = car(run, d)
            if c: c["slot"] = d; rows[a].append(c); r[a] = c
        races.append(r)
    print(f"レース {len(races)}")
    print(f"{'腕':6s} {'slot':4s} {'n':>3s} {'s100到達 中央':>12s} {'lap1 中央':>9s} {'発進20s罰/台':>12s} {'ブースト1発目 t/v':>16s}")
    for a in arms:
        for d in ("d4", "d3", "d2", "d1"):
            v = [c for c in rows[a] if c["slot"] == d]
            if not v: continue
            t1 = [c["t100"] for c in v if c["t100"]]; l1 = [c["lap1"] for c in v if c["lap1"]]
            bt = [c["boost"][0] for c in v if c["boost"]]; bv = [c["boost"][1] for c in v if c["boost"]]
            print(f"{a:6s} {d:4s} {len(v):3d} {st.median(t1) if t1 else float('nan'):12.2f} {st.median(l1) if l1 else float('nan'):9.2f} {sum(c['early'] for c in v)/len(v):12.2f} {(f'{st.median(bt):.1f}s/{st.median(bv):.1f}' if bt else '—'):>16s}")
    A0, A1, B0, B1 = arms
    print("\n同スロットの対（処置−既定・レース内は無理なので同 slot の順序対）は本数が要る。ここでは腕×slot の中央値差だけ出す:")
    for d in ("d4", "d3", "d2", "d1"):
        base = [c["t100"] for a in (A0, A1) for c in rows[a] if c["slot"] == d and c["t100"]]
        tr = [c["t100"] for a in (B0, B1) for c in rows[a] if c["slot"] == d and c["t100"]]
        if base and tr: print(f"  {d}: s100到達 処置 {st.median(tr):.2f} − 既定 {st.median(base):.2f} = {st.median(tr)-st.median(base):+.2f} s  (n {len(tr)}/{len(base)})")
    e_b = [c["early"] for a in (A0, A1) for c in rows[a]]; e_t = [c["early"] for a in (B0, B1) for c in rows[a]]
    print(f"  発進20秒内の罰/台: 処置 {st.mean(e_t):.2f} 対 既定 {st.mean(e_b):.2f}")
if __name__ == "__main__":
    arms = tuple(sys.argv[2].split(",")) if len(sys.argv) > 2 else ("base", "baser", "fl", "flr")
    main(sys.argv[1], arms)
