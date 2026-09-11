"""ゴースト戦（②）の判定（§113 の事前登録どおり・09-11）。1 台 ABBA・相手は他チームの記録軌跡。
① 陽性対照: 全本で `他車2台` の認識と FOLLOW/OVERTAKE の出現
② 雑音床: A 対 A（同一設定）の対の差（ABBA の A-A）
③ 主指標: 6 周の総秒中央 A 対 B（レース順の対・符号検定）
④ 決勝の形の数字: 清走 240.5 秒との差 ＝「2 位チームの交通で失う時間」
⑤ 副: FOLLOW 秒／OVERTAKE 秒／継続落ち回数／壁罰秒
使い方: python3 ghost_report.py output/ghost_ab.manifest
"""
import collections, json, os, re, statistics as st, sys
from math import comb
EGO = re.compile(r"\[(\d{10}\.\d+)\].*🏁ego .* v=([-+\d.]+) .*\| (FREE|FOLLOW|OVERTAKE)\b")
NCAR = re.compile(r"他車(\d+)台")
DROP = re.compile(r"🛑継続落ち")
CLEAN = 240.5


def one(run):
    log = f"output/{run}/d1/autoware.log"
    det = None
    for c in (f"output/{run}/d1/result-summary.json", f"output/{run}/result-summary.json", f"output/{run}/d1-result-details.json"):
        if os.path.exists(c): det = c; break
    if not os.path.exists(log): return None
    t = open(log, errors="ignore").read()
    rows = [(float(a), float(v), m) for a, v, m in EGO.findall(t)]
    go = [r[0] for r in rows if r[1] > 0.5]; t0 = go[0] if go else (rows[0][0] if rows else 0)
    rows = [r for r in rows if r[0] >= t0]
    md = collections.Counter(m for _, _, m in rows)
    seen = collections.Counter(int(n) for n in NCAR.findall(t))
    r = {"follow": md["FOLLOW"] * 0.5, "ot": md["OVERTAKE"] * 0.5, "drops": len(DROP.findall(t)),
         "saw2": seen.get(2, 0) / max(sum(seen.values()), 1), "modes": bool(md["FOLLOW"] or md["OVERTAKE"])}
    if det:
        d = json.load(open(det)); v = d["vehicles"][0] if isinstance(d.get("vehicles"), list) and d["vehicles"] else d
        r["tot"] = v.get("total_lap_time"); r["laps"] = v.get("lap_count"); r["fin"] = v.get("finished")
        pk = (v.get("penalty_by_kind") or {}); r["wall_s"] = pk.get("wall", {}).get("total_seconds", 0.0)
    return r


def sign(d):
    pos = sum(1 for x in d if x > 0); neg = sum(1 for x in d if x < 0); n = pos + neg
    if n == 0: return pos, neg, 1.0
    k = min(pos, neg); return pos, neg, min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)


def main(man):
    seq = []
    for line in open(man):
        f = line.split()
        if len(f) < 2: continue
        r = one(f[1])
        if r: seq.append((f[0], f[1], r))
    A = [r for a, _, r in seq if a == "A"]; B = [r for a, _, r in seq if a == "B"]
    print(f"本数 A {len(A)} / B {len(B)}")
    print("\n① 陽性対照: 他車2台を見た割合 中央 A {:.0%} B {:.0%} ／ FOLLOW/OVERTAKE 出現 A {}/{} B {}/{}".format(
        st.median([r["saw2"] for r in A]) if A else 0, st.median([r["saw2"] for r in B]) if B else 0,
        sum(r["modes"] for r in A), len(A), sum(r["modes"] for r in B), len(B)))
    ta = [r["tot"] for r in A if r.get("tot")]; tb = [r["tot"] for r in B if r.get("tot")]
    if ta and tb:
        print(f"\n③ 総秒中央  A {st.median(ta):.1f}  B {st.median(tb):.1f}  差(B−A) {st.median(tb)-st.median(ta):+.1f}")
        # ABBA の並びで A,B,B,A → 対 (A1,B1),(A2,B2)
        pairs = []
        for i in range(0, len(seq) - 3, 4):
            g = seq[i:i + 4]
            if [x[0] for x in g] == ["A", "B", "B", "A"] and all(x[2].get("tot") for x in g):
                pairs += [(g[0][2]["tot"], g[1][2]["tot"]), (g[3][2]["tot"], g[2][2]["tot"])]
                # ② 帰無: A-A と B-B
        aa = [seq[i][2]["tot"] - seq[i + 3][2]["tot"] for i in range(0, len(seq) - 3, 4) if all(seq[i + k][2].get("tot") for k in (0, 3))]
        d = [b - a for a, b in pairs]
        pos, neg, p = sign(d)
        print(f"   対 {len(pairs)} 組: B が速い {neg} / A が速い {pos}  対の差 中央 {st.median(d) if d else 0:+.1f}  p={p:.3f}")
        print(f"② 雑音床 A−A の対の差: 中央 {st.median([abs(x) for x in aa]) if aa else float('nan'):.1f} 秒 (n={len(aa)})  ← 処置差がこれ以下なら言わない")
        allt = ta + tb
        print(f"\n④ ★決勝の形の数字: 総秒中央 {st.median(allt):.1f} 秒 ＝ 清走 {CLEAN} 秒 + **{st.median(allt)-CLEAN:+.1f} 秒**（2 位チームの交通で失う時間）")
        print(f"   完走 {sum(1 for r in A+B if r.get('fin'))}/{len(A+B)}  420 秒超 {sum(1 for x in allt if x>420)}")
    for k, lab in (("follow", "FOLLOW 秒"), ("ot", "OVERTAKE 秒"), ("drops", "継続落ち"), ("wall_s", "壁罰秒")):
        va = [r.get(k, 0) for r in A]; vb = [r.get(k, 0) for r in B]
        print(f"⑤ {lab:10s} A 中央 {st.median(va):6.1f}  B 中央 {st.median(vb):6.1f}")


if __name__ == "__main__":
    main(sys.argv[1])
