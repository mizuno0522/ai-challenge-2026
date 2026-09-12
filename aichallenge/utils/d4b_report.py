"""§129-4 D4b（弧長刻み）の判定: 荒らし 4 台で「縮退域の滞在秒」と「その帯の舵」を腕別に出す（機構線）＋害の線。
縮退域 = 自車 v ≤ 0.78 m/s（地平が車体長を割る速度）かつ前走車 6 m 以内（FOLLOW/OVERTAKE 行の lead=<gap>m）。
🏁ego 行から v と 指令 舵 を取り、直近の lead 距離と組にする（tactics 行は 0.5 s ごと）。
使い方: python3 d4b_report.py output/duel4_d4b_crawl.manifest [base,baser,d4b]
"""
import json, os, re, statistics as st, sys, collections
from math import comb
TS = re.compile(r"\[(\d{10}\.\d+)\]"); EGO = re.compile(r"🏁ego .* v=([-+\d.]+) 指令 舵=([-+\d.]+)")
LEAD = re.compile(r"lead=([-\d.]+)m/")
def sign(d):
    p = sum(1 for x in d if x > 0); n = sum(1 for x in d if x < 0); m = p + n; k = min(p, n)
    return p, n, (min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m) if m else 1.0)
def car(run, d):
    log = f"output/{run}/{d}/autoware.log"; det = f"output/{run}/{d}-result-details.json"
    if not (os.path.exists(log) and os.path.exists(det)): return None
    lead = None; lead_t = 0.0; sec = 0.0; steer = []; prev_t = None; launched = False
    for line in open(log, errors="ignore"):
        m = TS.search(line)
        if not m: continue
        t = float(m.group(1))
        l = LEAD.search(line)
        if l: lead = float(l.group(1)); lead_t = t
        e = EGO.search(line)
        if not e: continue
        v = abs(float(e.group(1))); s = abs(float(e.group(2)))
        if v > 0.5: launched = True
        if launched and v <= 0.78 and lead is not None and t - lead_t < 1.0 and lead <= 6.0:
            if prev_t is not None: sec += min(t - prev_t, 0.5)
            steer.append(s)
        prev_t = t
    j = json.load(open(det)); pk = j.get("penalty_by_kind") or {}
    return dict(deg_sec=sec, steer_p50=(st.median(steer) if steer else None), n=len(steer), tot=j.get("total_lap_time"), fin=j.get("finished"),
                pen=j.get("penalty_count", 0), crash=pk.get("crash", {}).get("count", 0), wall=pk.get("wall", {}).get("count", 0))
def main(man, arms):
    races = []
    for line in open(man):
        f = line.rstrip("\n").split("\t")
        if len(f) < 7: continue
        run = f[1]; am = {c.split("=")[0]: c.split("=")[1] for c in f[2:6]}
        hz = [float(x) for x in f[6].replace("hz=", "").split() if x not in ("?", "")]
        if hz and min(hz) < 29.5: continue
        r = {}
        for d, a in am.items():
            c = car(run, d)
            if c: r[a] = c
        races.append(r)
    print(f"レース {len(races)}（Hz<29.5 除外後）")
    print(f"{'腕':6s} {'縮退域秒 中央':>12s} {'その帯の|舵| p50':>14s} {'tick数':>7s} {'罰回数/台':>9s} {'接触/台':>7s} {'壁/台':>6s} {'総秒中央':>8s} {'>420/未完走':>10s}")
    for a in arms:
        v = [r[a] for r in races if a in r]
        if not v: continue
        sp = [x["steer_p50"] for x in v if x["steer_p50"] is not None]
        print(f"{a:6s} {st.median(x['deg_sec'] for x in v):12.1f} {(st.median(sp) if sp else float('nan')):14.3f} {sum(x['n'] for x in v):7d} {st.mean(x['pen'] for x in v):9.2f} {st.mean(x['crash'] for x in v):7.2f} {st.mean(x['wall'] for x in v):6.2f} {st.median(x['tot'] for x in v):8.1f} {sum(1 for x in v if (x['tot'] or 0)>420 or not x['fin']):10d}")
    A0, A1, T = arms[0], arms[1], arms[2]
    print(f"\n対の差 {T}−{A0}／帰無 {A1}−{A0}")
    for key, lab in (("deg_sec", "縮退域秒"), ("pen", "罰回数"), ("tot", "総秒")):
        d = [r[T][key] - r[A0][key] for r in races if T in r and A0 in r and r[T][key] is not None and r[A0][key] is not None]
        d0 = [r[A1][key] - r[A0][key] for r in races if A1 in r and A0 in r and r[A1][key] is not None and r[A0][key] is not None]
        p, n, pv = sign(d); p0, n0, pv0 = sign(d0)
        print(f"  {lab:6s} 処置: 中央 {st.median(d):+8.2f} 減 {n} : 増 {p} p={pv:.3f}   帰無: 中央 {st.median(d0):+8.2f} 減 {n0} : 増 {p0} p={pv0:.3f}")
if __name__ == "__main__":
    arms = tuple(sys.argv[2].split(",")) if len(sys.argv) > 2 else ("base", "baser", "d4b")
    main(sys.argv[1], arms)
