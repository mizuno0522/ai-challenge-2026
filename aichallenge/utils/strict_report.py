"""§114 判定: 着手を通し切れる場所に限る（MPPI_PASS_LEN_MAX 15→30）・荒らし 4 台・帰無ペア 1 組。
予測（先に書いた）: 着手回数 −50%・継続落ち −50%・壁罰秒 減・総秒は動かない。
合格線: ①継続落ち（レース内対の符号検定 p<0.05 で減）②壁罰秒が増えない ③総秒が帰無ペア差より悪化しない。
使い方: python3 strict_report.py output/duel4_strict.manifest [処置腕の名前=strict]   （§118 は gate_only）
"""
import collections, json, os, re, statistics as st, sys
from math import comb
DROP = re.compile(r"🛑継続落ち"); EGO = re.compile(r"🏁ego .* v=([-+\d.]+) .*\| (FREE|FOLLOW|OVERTAKE)\b")
ESC0 = re.compile(r"Escape started \(dir=\w+, streak=0\)")


def car(run, c):
    log = f"output/{run}/{c}/autoware.log"; det = f"output/{run}/{c}-result-details.json"
    if not os.path.exists(log): return None
    t = open(log, errors="ignore").read()
    rows = EGO.findall(t); n = len(rows) or 1
    r = {"drops": len(DROP.findall(t)), "ot": sum(1 for _, m in rows if m == "OVERTAKE") * 0.5,
         "follow": sum(1 for _, m in rows if m == "FOLLOW") * 0.5, "esc": len(ESC0.findall(t))}
    # 着手回数 = FOLLOW/FREE → OVERTAKE の遷移
    prev = None; k = 0
    for _, m in rows:
        if m == "OVERTAKE" and prev != "OVERTAKE": k += 1
        prev = m
    r["commits"] = k
    if os.path.exists(det):
        d = json.load(open(det)); r["tot"] = d.get("total_lap_time"); r["fin"] = bool(d.get("finished"))
        pk = d.get("penalty_by_kind") or {}
        r["wall_s"] = pk.get("wall", {}).get("total_seconds", 0.0); r["wall"] = pk.get("wall", {}).get("count", 0)
        r["crash"] = pk.get("crash", {}).get("count", 0); r["pen"] = d.get("penalty_count") or 0
    return r


def sign(d):
    pos = sum(1 for x in d if x > 0); neg = sum(1 for x in d if x < 0); n = pos + neg
    if n == 0: return pos, neg, 1.0
    k = min(pos, neg); return pos, neg, min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)


def main(man, treat="strict"):
    races = collections.defaultdict(dict)
    for line in open(man):
        f = line.split("\t")
        if len(f) < 6: continue
        run = f[1].strip()
        for c in f[2:6]:
            c = c.strip()
            if "=" not in c: continue
            cc, arm = c.split("="); r = car(run, cc)
            if r: races[run][arm] = r
    arms = ("base", "baser", treat)
    per = {a: [r[a] for r in races.values() if a in r] for a in arms}
    print(f"レース {len(races)}")
    print(f"\n{'腕':7s} {'着手/台':>7s} {'継続落ち':>8s} {'OT秒':>6s} {'FOLLOW秒':>8s} {'壁罰秒':>7s} {'壁件':>5s} {'接触':>5s} {'総秒中央':>8s} {'420超':>5s}")
    for a in arms:
        v = per[a]; n = max(len(v), 1)
        print(f"{a:7s} {st.median([r['commits'] for r in v]):7.1f} {st.median([r['drops'] for r in v]):8.1f} {st.median([r['ot'] for r in v]):6.1f} "
              f"{st.median([r['follow'] for r in v]):8.1f} {st.median([r.get('wall_s',0) for r in v]):7.1f} {sum(r.get('wall',0) for r in v)/n:5.2f} "
              f"{sum(r.get('crash',0) for r in v)/n:5.2f} {st.median([r['tot'] for r in v if r.get('tot')]):8.1f} {sum(1 for r in v if (r.get('tot') or 0)>420):5d}")
    print(f"\n★レース内対の符号検定（負＝{treat} が少ない/速い）  ／ 帰無ペア base−baser を同じ形で")
    for key, lab in (("commits", "着手回数"), ("drops", "継続落ち"), ("wall_s", "壁罰秒"), ("pen", "罰回数"), ("tot", "総秒")):
        for a, b, lab2 in (("base", treat, "処置"), ("base", "baser", "帰無")):
            d = [r[b][key] - r[a][key] for r in races.values() if a in r and b in r and r[a].get(key) is not None and r[b].get(key) is not None]
            if not d: continue
            pos, neg, p = sign(d)
            print(f"  {lab:6s} {lab2}  減 {neg:2d} : 増 {pos:2d}  対の差 中央 {st.median(d):+8.2f}  p={p:.3f}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "strict")
