"""W1（追い越し所要距離を出せる速度で計算）の判定（§108 の事前登録どおり・09-11）。

腕: base / w1 / w1c / crawl（荒らし 1 台）。帰無ペアが無いので **レース内で対にした符号検定**。
① 陽性対照: w1 腕で相手 <3 m/s のときの L 中央 < 10 m（base は 15）／「通れない(15m先まで)」が base 比 −50%
② 門: 壁型 ≥ 0.35 回/台/レース
③ 主指標: 遅い前車(<3 m/s)の後ろに居た tick／台、base 対 w1、符号検定 p<0.05
④ 副: 総秒（レース内対）、FOLLOW 比率、420 秒超
⑤ 代償: 壁事象/台・接触事象/台が base の 1.5 倍を超えたら害
使い方: python3 w1_report.py output/duel4_w1.manifest
"""
import collections, json, os, re, statistics as st, sys
from math import comb
import numpy as np

EGO = re.compile(r"\[(\d{10}\.\d+)\].*🏁ego .* v=([-+\d.]+)")
LEAD = re.compile(r"\| (FOLLOW|OVERTAKE) lead=([\d.]+)m/([\d.]+)m/s")
MODE = re.compile(r"\| (FREE|FOLLOW|OVERTAKE)\b")
LVAL = re.compile(r"相手lat=[-+\d.]+ L=([\d.]+)m")
BLK15 = re.compile(r"通れない\(15m先まで\)")
ESC0 = re.compile(r"Escape started \(dir=\w+, streak=0\).*?型=(\w+)")


def sign(d):
    pos = sum(1 for x in d if x > 0); neg = sum(1 for x in d if x < 0); n = pos + neg
    if n == 0: return pos, neg, 1.0
    k = min(pos, neg); return pos, neg, min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)


def car(run, c):
    log = f"output/{run}/{c}/autoware.log"; det = f"output/{run}/{c}-result-details.json"
    if not os.path.exists(log): return None
    t = open(log, errors="ignore").read()
    r = {"slow_lead": sum(1 for m, d, s in LEAD.findall(t) if float(s) < 3.0),
         "L": [float(x) for x in LVAL.findall(t)], "blk15": len(BLK15.findall(t)),
         "wall_ep": sum(1 for k in ESC0.findall(t) if k == "wall")}
    md = collections.Counter(MODE.findall(t)); tot = sum(md.values()) or 1
    r["follow%"] = md["FOLLOW"] / tot
    if os.path.exists(det):
        d = json.load(open(det)); r["tot"] = d.get("total_lap_time"); r["fin"] = bool(d.get("finished"))
        pk = d.get("penalty_by_kind") or {}
        r["wall"] = pk.get("wall", {}).get("count", 0); r["crash"] = pk.get("crash", {}).get("count", 0)
    return r


def main(man):
    races = collections.defaultdict(dict)
    for line in open(man):
        f = line.split("\t")
        if len(f) < 6: continue
        run = f[1].strip()
        for c in f[2:6]:
            c = c.strip()
            if "=" not in c: continue
            cc, arm = c.split("=")
            r = car(run, cc)
            if r: races[run][arm] = r
    arms = ("base", "w1", "w1c")
    per = {a: [r[a] for r in races.values() if a in r] for a in arms}
    print(f"レース {len(races)}")
    print("\n① 陽性対照（L と 通れない(15m)）")
    for a in arms:
        L = [x for r in per[a] for x in r["L"]]
        print(f"  {a:5s} L 中央 {st.median(L) if L else float('nan'):5.1f} m (n={len(L)})  "
              f"通れない(15m) 合計 {sum(r['blk15'] for r in per[a])}")
    b15 = sum(r["blk15"] for r in per["base"]); w15 = sum(r["blk15"] for r in per["w1"])
    print(f"  ⇒ 通れない(15m) w1/base = {w15/max(b15,1):.2f}（合格 ≤0.50）")
    print("\n② 門: 壁型 回/台/レース  " + "  ".join(f"{a} {sum(r['wall_ep'] for r in per[a])/max(len(per[a]),1):.2f}" for a in arms) + "  （合格 ≥0.35）")
    print("\n③④ レース内対の符号検定（base 対 各腕・負なら処置が良い）")
    for a in ("w1", "w1c"):
        for key, lab in (("slow_lead", "遅い前車の後ろ tick"), ("tot", "総秒"), ("follow%", "FOLLOW比"), ("wall", "壁罰"), ("crash", "接触罰")):
            d = [r[a][key] - r["base"][key] for r in races.values() if a in r and "base" in r and r[a].get(key) is not None and r["base"].get(key) is not None]
            if not d: continue
            pos, neg, p = sign(d)
            print(f"  {a:4s} {lab:14s} 処置が良い {neg:2d} : 悪い {pos:2d}  対の差 中央 {st.median(d):+8.2f}  p={p:.3f}")
    print("\n⑤ 代償と完走")
    for a in arms:
        v = per[a]; n = max(len(v), 1)
        print(f"  {a:5s} 壁 {sum(r.get('wall',0) for r in v)/n:.2f}/台  接触 {sum(r.get('crash',0) for r in v)/n:.2f}/台  "
              f"420超 {sum(1 for r in v if (r.get('tot') or 0) > 420)}/{len(v)}  未完走 {sum(1 for r in v if not r.get('fin'))}")


if __name__ == "__main__":
    main(sys.argv[1])
