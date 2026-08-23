#!/usr/bin/env python3
"""ABBA の**ペア単位**で差を見る。連続2本が1ペア（OFF→ON / ON→OFF が交互）。"""
import json, os, sys, statistics as st, random
sys.path.insert(0, "aichallenge/utils")
import verdict

man = sys.argv[1]
rows = []
for line in open(man):
    f = line.split("\t")
    run, lbl = f[0], f[1]
    rd = f"output/{run}"
    summ = json.load(open(f"{rd}/result-summary.json"))
    v = [x for x in summ["vehicles"] if x["vehicle_number"] == 1][0]
    q = json.load(open(f"{rd}/d1-result-details.json"))
    bk = q.get("penalty_by_kind", {})
    expo, s4, b0, b1, b2 = verdict.slow_and_pen(rd, 1, v["lap_count"])
    hold = 0.0
    lg = open(f"{rd}/d1/autoware.log", errors="ignore").read()
    import re
    m = re.findall(r"並走保持 (\d+)回/([0-9.]+)秒", lg)
    if m:
        hold = float(m[-1][1])
    rows.append(dict(run=run, lbl=lbl, laps=v["lap_count"], total=v["total_lap_time"],
                     v4=s4, stop=b0, expo=expo, hold=hold,
                     crash=bk.get("crash", {}).get("total_seconds", 0.0),
                     wall=bk.get("wall", {}).get("total_seconds", 0.0)))

print(f"  {'run':<16}{'腕':<7}{'v<4/周':>8}{'停止/周':>8}{'crash秒':>9}{'wall秒':>8}"
      f"{'総秒':>8}{'曝露':>7}{'保持秒':>7}")
for r in rows:
    print(f"  {r['run']:<16}{r['lbl']:<7}{r['v4']:8.2f}{r['stop']:8.2f}{r['crash']:9.1f}"
          f"{r['wall']:8.1f}{r['total']:8.1f}{r['expo']:7.0f}{r['hold']:7.1f}")

print("\n  === ペア差（HOLD3 − BASE・負が良い） ===")
keys = ["v4", "stop", "crash", "wall", "total"]
diffs = {k: [] for k in keys}
for i in range(0, len(rows), 2):
    a, b = rows[i], rows[i + 1]
    on, off = (a, b) if a["lbl"] == "HOLD3" else (b, a)
    for k in keys:
        diffs[k].append(on[k] - off[k])
    print(f"  ペア{i//2+1}  v<4 {on['v4']-off['v4']:+6.2f}  "
          f"crash {on['crash']-off['crash']:+6.1f}  wall {on['wall']-off['wall']:+6.1f}  "
          f"総秒 {on['total']-off['total']:+7.1f}")

def sign_p(d):
    """符号検定（両側）。0は除く。"""
    d = [x for x in d if abs(x) > 1e-9]
    n = len(d); k = sum(1 for x in d if x < 0)
    if n == 0: return 1.0, 0, 0
    from math import comb
    tail = sum(comb(n, j) for j in range(0, min(k, n - k) + 1)) / 2 ** n
    return min(1.0, 2 * tail), k, n

print("\n  === まとめ ===")
for k in keys:
    d = diffs[k]
    p, neg, n = sign_p(d)
    # ブートストラップ 95% CI（ペア差の平均）
    random.seed(0)
    bs = sorted(st.mean(random.choices(d, k=len(d))) for _ in range(20000))
    lo, hi = bs[int(0.025 * len(bs))], bs[int(0.975 * len(bs))]
    print(f"  {k:<6} 平均差 {st.mean(d):+7.2f}  中央 {st.median(d):+7.2f}  "
          f"95%CI [{lo:+7.2f},{hi:+7.2f}]  改善ペア {neg}/{n}  符号検定 p={p:.3f}")
