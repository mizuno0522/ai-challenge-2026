"""停止からの再発進（v<0.3 に落ちてから v>1.5 に戻るまでの秒）を腕別に出す（§129-4 の機構線の第 2 計器・09-13）。
D4b が効くなら「止まった後に舵を選べる」＝再発進が速く、再発進中の |舵| が大きい。脱出（BT）区間は除かない（実戦の合計時間で見る）。
使い方: python3 restart_report.py output/duel4_d4b_crawl.manifest base,baser,d4b
"""
import json, os, re, statistics as st, sys
from math import comb
TS = re.compile(r"\[(\d{10}\.\d+)\]"); EGO = re.compile(r"🏁ego .* v=([-+\d.]+) 指令 舵=([-+\d.]+)")
def sign(d):
    p = sum(1 for x in d if x > 0); n = sum(1 for x in d if x < 0); m = p + n; k = min(p, n)
    return p, n, (min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m) if m else 1.0)
def car(run, d):
    log = f"output/{run}/{d}/autoware.log"
    if not os.path.exists(log): return None
    launched = False; stop_t = None; eps = []; steer = []
    for line in open(log, errors="ignore"):
        m = TS.search(line); e = EGO.search(line)
        if not (m and e): continue
        t = float(m.group(1)); v = abs(float(e.group(1))); s = abs(float(e.group(2)))
        if v > 1.5: launched = True
        if not launched: continue
        if stop_t is None and v < 0.3: stop_t = t
        elif stop_t is not None:
            steer.append(s)
            if v > 1.5: eps.append(t - stop_t); stop_t = None
    return dict(n=len(eps), total=sum(eps), med=(st.median(eps) if eps else None), steer=(st.median(steer) if steer else None))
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
    print(f"レース {len(races)}")
    print(f"{'腕':6s} {'停止→再発進 回/台':>16s} {'合計秒/台 中央':>13s} {'1回の秒 中央':>11s} {'再発進中|舵| p50':>14s}")
    for a in arms:
        v = [r[a] for r in races if a in r]
        meds = [x["med"] for x in v if x["med"] is not None]; sts = [x["steer"] for x in v if x["steer"] is not None]
        print(f"{a:6s} {st.mean(x['n'] for x in v):16.2f} {st.median(x['total'] for x in v):13.1f} {(st.median(meds) if meds else float('nan')):11.1f} {(st.median(sts) if sts else float('nan')):14.3f}")
    A0, A1, T = arms
    for key, lab in (("total", "合計秒"), ("n", "回数")):
        d = [r[T][key] - r[A0][key] for r in races if T in r and A0 in r]; d0 = [r[A1][key] - r[A0][key] for r in races if A1 in r and A0 in r]
        p, n, pv = sign(d); p0, n0, pv0 = sign(d0)
        print(f"  {lab:4s} {T}−{A0}: 中央 {st.median(d):+7.2f} 減 {n} : 増 {p} p={pv:.3f}   帰無: 中央 {st.median(d0):+7.2f} 減 {n0} : 増 {p0} p={pv0:.3f}")
if __name__ == "__main__":
    main(sys.argv[1], tuple(sys.argv[2].split(",")) if len(sys.argv) > 2 else ("base", "baser", "d4b"))
