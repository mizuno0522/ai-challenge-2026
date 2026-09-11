"""接触（crash）の罰を「そのとき前に居た相手の速さ」で層別する（§119.3・§118 の読み方・09-11）。
門を狭める効果は相手 ≤2.5 で得・3.5-4.5 で害（サロゲート）なので、荒らし 4 台の接触を相手速度の帯で数える。
相手の速さは autoware.log の戦術行 `lead=<gap>m/<v>m/s`（FOLLOW/OVERTAKE/🎯 行）から、罰の直前 2 秒以内の最後の値を取る。
時刻合わせ: 罰の race_time は「発進（🏁ego の v>0.5 の最初）」を 0 とみなす近似（±1 s）。
使い方: python3 crash_by_lead_speed.py output/duel4_narrow.manifest
"""
import collections, json, os, re, sys
TS = re.compile(r"\[(\d{10}\.\d+)\]"); EGO = re.compile(r"🏁ego .* v=([-+\d.]+)"); LEAD = re.compile(r"lead=([-\d.]+)m/([-\d.]+)m/s")
BANDS = (("<1", 0, 1.0), ("1-3", 1.0, 3.0), ("3-5", 3.0, 5.0), (">=5", 5.0, 99.0))
def band(v):
    for n, lo, hi in BANDS:
        if lo <= v < hi: return n
    return None
def car(run, c):
    log = f"output/{run}/{c}/autoware.log"; det = f"output/{run}/{c}-result-details.json"
    if not (os.path.exists(log) and os.path.exists(det)): return None
    ts_lead, t0 = [], None
    for line in open(log, errors="ignore"):
        m = TS.search(line)
        if not m: continue
        t = float(m.group(1))
        if t0 is None:
            e = EGO.search(line)
            if e and float(e.group(1)) > 0.5: t0 = t
        l = LEAD.search(line)
        if l: ts_lead.append((t, float(l.group(1)), float(l.group(2))))
    if t0 is None: return None
    out = collections.Counter(); n_crash = 0
    for ev in json.load(open(det)).get("penalty_events") or []:
        if ev.get("kind") != "crash": continue
        n_crash += 1; te = t0 + float(ev["race_time"])
        cand = [(t, g, v) for t, g, v in ts_lead if te - 2.0 <= t <= te + 0.2]
        if not cand: out["相手なし"] += 1; continue
        _, g, v = cand[-1]; out[band(v) or "?"] += 1
    return out, n_crash
def main(man):
    per = collections.defaultdict(collections.Counter); cars = collections.Counter()
    for line in open(man):
        f = line.split("\t")
        if len(f) < 6: continue
        run = f[1].strip()
        for c in f[2:6]:
            c = c.strip()
            if "=" not in c: continue
            cc, arm = c.split("="); r = car(run, cc)
            if r is None: continue
            per[arm].update(r[0]); cars[arm] += 1
    cols = [b[0] for b in BANDS] + ["相手なし"]
    print(f"{'腕':10s} {'台':>3s} " + " ".join(f"{c:>6s}" for c in cols) + "   （接触の罰の件数／台・直前 2 秒の lead 速度で層別）")
    for arm in per:
        n = max(cars[arm], 1)
        print(f"{arm:10s} {cars[arm]:3d} " + " ".join(f"{per[arm][c]/n:6.2f}" for c in cols))
if __name__ == "__main__":
    main(sys.argv[1])
