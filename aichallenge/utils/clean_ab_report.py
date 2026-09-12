"""清走 ABBA（clean_ab.sh）の判定: 腕ごとの総秒と、ABBA の対（A1-B1・B2-A2）で B−A の中央値と符号検定（09-12 §125）。
陽性対照: ブースト発火位置（`Boost triggered at s=`）が現行区間 26-63 / 132-167 の外に出ているか（B 腕）。
使い方: python3 clean_ab_report.py output/clean_boostwin.manifest
"""
import json, os, re, statistics as st, sys
from math import comb
BOOST = re.compile(r"Boost triggered at s=(\d+)m")
def run(r):
    f = f"output/{r}/d1-result-details.json"
    if not os.path.exists(f): return None
    d = json.load(open(f)); log = f"output/{r}/d1/autoware.log"
    s = [int(x) for x in BOOST.findall(open(log, errors="ignore").read())] if os.path.exists(log) else []
    return {"tot": d.get("total_lap_time"), "laps": d.get("lap_count"), "pen": d.get("penalty_count"), "fin": d.get("finished"), "boost_s": s}
def sign(d):
    p = sum(1 for x in d if x > 0); n = sum(1 for x in d if x < 0); m = p + n; k = min(p, n)
    return p, n, (min(1.0, 2 * sum(comb(m, i) for i in range(k + 1)) / 2 ** m) if m else 1.0)
def main(man):
    rows = []
    for line in open(man):
        f = line.rstrip("\n").split("\t")
        if len(f) < 2: continue
        r = run(f[1].strip())
        if r: rows.append((f[0].strip(), f[1].strip(), r))
    arms = sorted({a for a, _, _ in rows})
    print(f"本数 {len(rows)}")
    for a in arms:
        v = [r for x, _, r in rows if x == a and r["tot"]]
        outside = sum(1 for r in v for s in r["boost_s"] if not (26 <= s <= 63 or 132 <= s <= 167)); fires = sum(len(r["boost_s"]) for r in v)
        print(f"  {a or 'A(既定)':10s} n={len(v)} 総秒 中央 {st.median([r['tot'] for r in v]):.1f} 最良 {min(r['tot'] for r in v):.1f} 最悪 {max(r['tot'] for r in v):.1f} "
              f"罰 {sum(r['pen'] or 0 for r in v)} 未完走 {sum(1 for r in v if not r['fin'])} ブースト発火 {fires}（区間外 {outside}）")
    # ABBA 対: 連続する 4 本 A B B A → (B1−A1), (B2−A2)
    diffs = []
    for i in range(0, len(rows) - 3, 4):
        q = rows[i:i + 4]
        if [x for x, _, _ in q] == [arms[0], arms[1], arms[1], arms[0]] and all(r["tot"] for _, _, r in q):
            diffs += [q[1][2]["tot"] - q[0][2]["tot"], q[2][2]["tot"] - q[3][2]["tot"]]
    if diffs:
        p, n, pv = sign(diffs)
        print(f"  対 B−A: n={len(diffs)} 中央 {st.median(diffs):+.2f} s  B が速い {n} : 遅い {p}  p={pv:.3f}   合格線 ≤ −1.4 s かつ 6/8")
if __name__ == "__main__":
    main(sys.argv[1])
