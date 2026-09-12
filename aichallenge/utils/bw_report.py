"""§129-1 ブースト区間解除の判定: bw/bwr 対 base/baser（duel4・帰無ペア同梱）。
合格線: ①対の差 bw−base 中央 ≤ −1.5 s かつ符号検定 p<0.05 ②罰回数 悪化方向でない ③480 超 増えず。
陽性対照: bw 腕の発火位置（Boost triggered at s=）が現行区間 26-63/132-167 の外 ≥50%。
使い方: python3 bw_report.py output/duel4_bw96.manifest [base,baser,bw,bwr]   （09-09 の検算は Ba,Bb,Wa,Wb）
"""
import json, os, re, statistics as st, sys, itertools, collections
from math import comb
BOOST = re.compile(r"Boost triggered at s=(\d+)m")
def sign(d):
    p = sum(1 for x in d if x > 0); n = sum(1 for x in d if x < 0); m = p + n; k = min(p, n)
    return p, n, (min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m) if m else 1.0)
races = []; fires = collections.defaultdict(list)
for line in open(sys.argv[1]):
    f = line.rstrip("\n").split("\t")
    if len(f) < 7: continue
    run = f[1]; arms = {c.split("=")[0]: c.split("=")[1] for c in f[2:6]}
    hz = [float(x) for x in f[6].replace("hz=", "").split() if x not in ("?", "")]
    if hz and min(hz) < 29.5: continue
    try: pos = {f"d{x['vehicle_number']}": x["final_position"] for x in json.load(open(f"output/{run}/result-summary.json"))["vehicles"]}
    except Exception: continue
    r = {}
    for d, a in arms.items():
        j = json.load(open(f"output/{run}/{d}-result-details.json"))
        r[a] = dict(pos=pos[d], pen=j["penalty_count"], tot=j["total_lap_time"], fin=j["finished"])
        log = f"output/{run}/{d}/autoware.log"
        if os.path.exists(log): fires[a] += [int(x) for x in BOOST.findall(open(log, errors="ignore").read())]
    races.append(r)
arms = tuple(sys.argv[2].split(",")) if len(sys.argv) > 2 else ("base", "baser", "bw", "bwr")
A0, A1, B0, B1 = arms
print(f"レース {len(races)}（Hz<29.5 除外後）")
print(f"{'腕':6s} 平均順位  2位以内  罰回数/台  総秒中央  >480  発火/台  区間外%")
for a in arms:
    v = [r[a] for r in races if a in r]; n = max(len(v), 1)
    out = sum(1 for s in fires[a] if not (26 <= s <= 63 or 132 <= s <= 167)); tot = len(fires[a])
    print(f"{a:6s} {st.mean(x['pos'] for x in v):8.2f} {sum(1 for x in v if x['pos']<=2):5d}/{n:<3d} {st.mean(x['pen'] for x in v):8.2f}  {st.median(x['tot'] for x in v):8.1f}  {sum(1 for x in v if x['tot']>480 or not x['fin']):4d}  {tot/n:6.2f}  {100*out/max(tot,1):5.0f}")
print("\n対の差（レース内・全処置対 bw−base, bw−baser, bwr−base, bwr−baser）／帰無 baser−base, bwr−bw")
for key, lab in (("tot", "総秒"), ("pos", "順位"), ("pen", "罰回数")):
    d = [r[b][key] - r[a][key] for r in races for a, b in ((A0, B0), (A1, B0), (A0, B1), (A1, B1)) if a in r and b in r]
    p, n, pv = sign(d)
    d0 = [r[A1][key] - r[A0][key] for r in races if A0 in r and A1 in r] + [r[B1][key] - r[B0][key] for r in races if B0 in r and B1 in r]
    p0, n0, pv0 = sign(d0)
    print(f"  {lab:4s} 処置: 中央 {st.median(d):+7.2f}  減 {n} : 増 {p}  p={pv:.3f}  (n={len(d)})   帰無: 中央 {st.median(d0):+7.2f}  減 {n0} : 増 {p0}  p={pv0:.3f}")
