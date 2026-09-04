#!/usr/bin/env python3
"""A/B の汎用判定（[BASE, BASE2, TREAT*, TREAT*2] 形式・帰無ペア 2 組）。元は S2 用（2026-09-04・台帳 §49）。事前登録した順で出す。

    ① ★左列(P1,P3) の総秒が 6.6 秒以上縮む   ← 進出の境目（3位−2位の中央）そのもの
    ② 右列(P2,P4) で悪化しない
    ③ 罰の生件数が増えない（決勝土俵では罰 1 件＝順位 1 つ）
    ④ 完走順（2 位以内）が悪化しない
    ⑤ ★4 スロット平均の 2 位以内率が下がらない（本番はスロットを選べない＝これが期待値）

⚠️ 雑音床は**帰無ペア**（BASE 対 BASE2 / TREAT 対 TREAT2＝同一設定）の開きから読む。
   処置の差がそれより小さければ「**決着せず**」と書く。埋もれた差を採用に読み替えない。
"""
import json, os, sys, statistics as st
from math import comb
import numpy as np
ROOT = "/home/mizuno/aichallenge-racingkart"


def sign_test(d):
    d = [x for x in d if x != 0]
    n = len(d); k = sum(1 for x in d if x < 0)
    if n == 0:
        return 0, 0, 1.0
    p = sum(comb(n, i) for i in range(0, min(k, n - k) + 1)) * 2 / 2 ** n
    return k, n, min(1.0, p)


def load(mf):
    races = []
    excl = 0
    for ln in open(mf):
        p = ln.rstrip("\n").split("\t")
        if len(p) < 6:
            continue
        hz = [float(v) for v in p[6].replace("hz=", "").split()
              if v not in ("?", "")] if len(p) > 6 else []
        if not hz or min(hz) < 29.0:
            excl += 1; continue
        slots = {int(c.split("=")[0][1]): c.split("=")[1] for c in p[2:6]}
        rows = {}
        ok = True
        for s in (1, 2, 3, 4):
            f = f"{ROOT}/output/{p[1]}/d{s}-result-details.json"
            if not os.path.exists(f):
                ok = False; break
            j = json.load(open(f))
            rows[s] = dict(arm=slots[s], laps=j["lap_count"], tot=j["total_lap_time"],
                           praw=j["penalty_count"],
                           pen=sum(e.get("duration", 0.0) for e in j["penalty_events"]))
        if not ok:
            continue
        order = sorted(rows.items(), key=lambda kv: (-kv[1]["laps"], kv[1]["tot"]))
        for i, (s, _) in enumerate(order):
            rows[s]["pos"] = i + 1
        races.append(rows)
    return races, excl


def kind(a):
    return "BASE" if a.startswith("BASE") else "TREAT"


def main(mf):
    races, excl = load(mf)
    print(f"== {os.path.basename(mf)}  有効 {len(races)} レース = {4*len(races)} 台（除外 {excl}）\n")

    print("【雑音床】帰無ペア（同一設定どうし）の開き — これより小さい差は読めない")
    for a, b in (("BASE", "BASE2"), ("V2X", "V2X2")):
        d = []
        for r in races:
            xa = [v["tot"] for v in r.values() if v["arm"] == a]
            xb = [v["tot"] for v in r.values() if v["arm"] == b]
            if xa and xb:
                d.append(np.mean(xb) - np.mean(xa))
        if d:
            print(f"   {a:6}対 {b:6} 総秒の対の差  中央 {st.median(d):+7.2f}s"
                  f"  平均 {np.mean(d):+7.2f}s  |中央| = **{abs(st.median(d)):.2f}s**")
    print()

    LEFT, RIGHT = (1, 3), (2, 4)
    # ⚠️ 左右の分割は情報として残すが、合格線は付けない（S2 の −6.6 は S2 専用だった）。
    for lab, ss, need in (("左列 (P1,P3)", LEFT, None),
                          ("右列 (P2,P4)", RIGHT, None)):
        d_tot, d_praw, d_pos = [], [], []
        for r in races:
            h = [r[s] for s in ss if kind(r[s]["arm"]) == "TREAT"]
            b = [r[s] for s in ss if kind(r[s]["arm"]) == "BASE"]
            if not h or not b:
                continue
            d_tot.append(np.mean([x["tot"] for x in h]) - np.mean([x["tot"] for x in b]))
            d_praw.append(np.mean([x["praw"] for x in h]) - np.mean([x["praw"] for x in b]))
            d_pos.append(np.mean([x["pos"] for x in h]) - np.mean([x["pos"] for x in b]))
        if not d_tot:
            continue
        k, n, pv = sign_test(d_tot)
        print(f"{lab}   （TREAT − BASE・同じレースの中で対にした n={n}）")
        print(f"   総秒     中央 {st.median(d_tot):+7.2f}s  平均 {np.mean(d_tot):+7.2f}s"
              f"   TREAT が速い本 {k}/{n}   p={pv:.3f}")
        print(f"   罰件数   中央 {st.median(d_praw):+7.2f}   平均 {np.mean(d_praw):+7.2f}")
        print(f"   平均順位 中央 {st.median(d_pos):+7.2f}   平均 {np.mean(d_pos):+7.2f}")
        if need is not None:
            print(f"   → 合格線 {need:+.1f}s に対して {st.median(d_tot):+.2f}s")
        print()

    print("③④⑤ 腕別（4 スロットぶんすべて）")
    print(f"   {'腕':8}{'n':>4}{'総秒中央':>10}{'罰件数平均':>11}{'平均順位':>9}{'2位以内':>10}{'未完走':>8}")
    arms = sorted({v["arm"] for r in races for v in r.values()})
    for a in arms:
        v = [x for r in races for x in r.values() if x["arm"] == a]
        print(f"   {a:8}{len(v):4d}{st.median([x['tot'] for x in v]):10.1f}"
              f"{np.mean([x['praw'] for x in v]):11.2f}"
              f"{np.mean([x['pos'] for x in v]):9.2f}"
              f"{sum(1 for x in v if x['pos']<=2):6d}/{len(v):<3}"
              f"{sum(1 for x in v if x['laps']<6 or x['tot']>420):5d}/{len(v):<3}")
    print()
    for lab, f in (("BASE 側", lambda a: kind(a) == "BASE"),
                   ("TREAT 側", lambda a: kind(a) == "TREAT")):
        v = [x for r in races for x in r.values() if f(x["arm"])]
        print(f"   ★{lab} まとめ  n={len(v)}  総秒中央 {st.median([x['tot'] for x in v]):.1f}"
              f"  罰 {np.mean([x['praw'] for x in v]):.2f}"
              f"  ⑤2位以内 {sum(1 for x in v if x['pos']<=2)}/{len(v)}"
              f" ({100*sum(1 for x in v if x['pos']<=2)/len(v):.0f}%)"
              f"  未完走 {sum(1 for x in v if x['laps']<6 or x['tot']>420)}")

    print("\n【参考】左列と右列の開きは縮んだか（処置の狙いそのもの）")
    for lab, f in (("BASE 側", "BASE"), ("TREAT 側", "TREAT")):
        d = []
        for r in races:
            L = [r[s]["tot"] for s in LEFT if kind(r[s]["arm"]) == f]
            R = [r[s]["tot"] for s in RIGHT if kind(r[s]["arm"]) == f]
            if L and R:
                d.append(np.mean(L) - np.mean(R))
        if d:
            print(f"   {lab}  左列 − 右列 の総秒  中央 {st.median(d):+7.2f}s  n={len(d)}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else f"{ROOT}/output/duel4_v2x.manifest")
