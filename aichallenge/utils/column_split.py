#!/usr/bin/env python3
"""左列が 13 秒どこで失っているか（S0・2026-09-04・台帳 §49）。

    python3 aichallenge/utils/column_split.py <manifest> [...]

【なぜ要るか】決勝土俵 40 レースで **左列(P1,P3) は右列(P2,P4) より 総秒 +13.06 s・
罰 +1.50 件・順位 +2.00**（p=1.4e-06・§46.4）。進出の境目 6.61 秒の 2 倍で、
**我々のどのチューニングよりも大きい**。処置を作る前に**どこで失うか**を決める。

答える 3 問:
  ① 周のどこで失うか        … 周ごとのラップ時間を左右で比べる
  ② 止まっている秒か遅い秒か … 速度帯（走行 v>=4 / 這い 1-4 / 停止 v<1）で比べる
  ③ 罰 1.50 件は何でどこか   … 種別（壁/接触）× 周 × 弧長 s の帯で比べる

⚠️ **同じレースの中で対にする**（レース間の雑音を持ち込まない）。
⚠️ 旧土俵で見つけた帯（s=30-60）を前提にしない。土俵が変わったので測り直す（§45）。
"""
import json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
from lap1_grid import track_cached

ROOT = "/home/mizuno/aichallenge-racingkart"
S, X, Y, PSI, K = course_map.load_line()
LEFT, RIGHT = (1, 3), (2, 4)


def car(run, slot):
    jf = os.path.join(ROOT, "output", run, f"d{slot}-result-details.json")
    if not os.path.exists(jf):
        return None
    j = json.load(open(jf))
    tr = track_cached(os.path.join(ROOT, "output", run, f"d{slot}"))
    if tr is None:
        return None
    t, x, y, v = tr
    if len(t) < 10 or not (v > 0.5).any():
        return None
    k0 = int(np.argmax(v > 0.5))
    t, x, y, v = t[k0:], x[k0:], y[k0:], v[k0:]
    dt = np.clip(np.diff(t, append=t[-1]), 0.0, 0.2)
    t0 = float(t[0])
    ev = []
    for e in j.get("penalty_events", []):
        rt = e.get("race_time", 0.0)
        k = int(max(0, min(np.searchsorted(t, t0 + rt), len(t) - 1)))
        i = int(np.argmin((X - x[k]) ** 2 + (Y - y[k]) ** 2))
        ev.append((e.get("kind", "?"), int(e.get("lap", 0)), float(S[i]),
                   float(e.get("duration", 0.0))))
    return dict(tot=float(j["total_lap_time"]), laps=int(j["lap_count"]),
                lap_times=list(j.get("lap_times", []) or []),
                praw=int(j["penalty_count"]),
                run=float(dt[v >= 4.0].sum()),
                crawl=float(dt[(v >= 1.0) & (v < 4.0)].sum()),
                stop=float(dt[v < 1.0].sum()), ev=ev)


def main(mfs):
    races = []
    for mf in mfs:
        for ln in open(mf):
            p = ln.rstrip("\n").split("\t")
            if len(p) < 6:
                continue
            hz = [float(q) for q in p[6].replace("hz=", "").split()
                  if q not in ("?", "")] if len(p) > 6 else []
            if not hz or min(hz) < 29.0:
                continue
            d = {}
            for s_ in (1, 2, 3, 4):
                c = car(p[1], s_)
                if c is None:
                    d = {}
                    break
                d[s_] = c
            if d:
                races.append(d)
    if not races:
        print("データ無し"); return
    print(f"== 決勝土俵 {len(races)} レース（左列 P1,P3 − 右列 P2,P4 を同一レース内で対にする）\n")

    def side(d, ss, key):
        return float(np.mean([d[s_][key] for s_ in ss]))

    print("① 周ごとのラップ時間 [s]（左 − 右）")
    print(f"   {'周':>4}{'左':>9}{'右':>9}{'★差':>9}{'累積差':>9}   n")
    cum = 0.0
    for lap in range(6):
        L, R = [], []
        for d in races:
            ls = [d[s_]["lap_times"][lap] for s_ in LEFT
                  if len(d[s_]["lap_times"]) > lap]
            rs = [d[s_]["lap_times"][lap] for s_ in RIGHT
                  if len(d[s_]["lap_times"]) > lap]
            if len(ls) == 2 and len(rs) == 2:
                L.append(np.mean(ls)); R.append(np.mean(rs))
        if not L:
            continue
        dif = float(np.mean(L) - np.mean(R)); cum += dif
        print(f"   {lap+1:>4}{np.mean(L):9.1f}{np.mean(R):9.1f}{dif:+9.2f}{cum:+9.2f}   {len(L)}")

    print("\n② 速度帯 [s]（左 − 右）")
    print(f"   {'成分':12}{'左':>9}{'右':>9}{'★差':>9}{'差の何%':>10}")
    tot_d = np.mean([side(d, LEFT, "tot") - side(d, RIGHT, "tot") for d in races])
    for k, lab in (("run", "走行 v>=4"), ("crawl", "這い 1-4"), ("stop", "停止 v<1")):
        a = np.mean([side(d, LEFT, k) for d in races])
        b = np.mean([side(d, RIGHT, k) for d in races])
        print(f"   {lab:12}{a:9.1f}{b:9.1f}{a-b:+9.2f}{100*(a-b)/max(tot_d,1e-9):9.0f}%")
    print(f"   {'総秒':12}"
          f"{np.mean([side(d,LEFT,'tot') for d in races]):9.1f}"
          f"{np.mean([side(d,RIGHT,'tot') for d in races]):9.1f}{tot_d:+9.2f}{100.0:9.0f}%")

    print("\n③ 罰 — 種別 × 周（件/レース・左列合計 対 右列合計）")
    kinds = sorted({e[0] for d in races for s_ in (1,2,3,4) for e in d[s_]["ev"]})
    print(f"   {'種別':8}{'周':>4}{'左':>8}{'右':>8}{'★差':>8}{'左の罰秒':>10}")
    for kind in kinds:
        for lap in (1, 2, 3, 4, 5, 6):
            l = np.mean([sum(1 for s_ in LEFT for e in d[s_]["ev"]
                             if e[0]==kind and e[1]==lap) for d in races])
            r = np.mean([sum(1 for s_ in RIGHT for e in d[s_]["ev"]
                             if e[0]==kind and e[1]==lap) for d in races])
            if l + r < 0.15:
                continue
            ls = np.mean([sum(e[3] for s_ in LEFT for e in d[s_]["ev"]
                              if e[0]==kind and e[1]==lap) for d in races])
            print(f"   {kind:8}{lap:>4}{l:8.2f}{r:8.2f}{l-r:+8.2f}{ls:10.1f}")

    print("\n③b 罰の場所 — 弧長 s の 30 m ビン（左列 対 右列・全周）")
    print(f"   {'s 帯':>12}{'左':>8}{'右':>8}{'★差':>8}{'左の罰秒':>10}")
    tot_s = float(S[-1])
    for lo in range(0, int(tot_s) + 1, 30):
        hi = lo + 30
        l = np.mean([sum(1 for s_ in LEFT for e in d[s_]["ev"] if lo<=e[2]<hi) for d in races])
        r = np.mean([sum(1 for s_ in RIGHT for e in d[s_]["ev"] if lo<=e[2]<hi) for d in races])
        if l + r < 0.15:
            continue
        ls = np.mean([sum(e[3] for s_ in LEFT for e in d[s_]["ev"] if lo<=e[2]<hi) for d in races])
        bar = "#" * int(round(max(0.0, l - r) * 10))
        print(f"   {f's{lo}-{hi}':>12}{l:8.2f}{r:8.2f}{l-r:+8.2f}{ls:10.1f}  {bar}")


if __name__ == "__main__":
    main(sys.argv[1:] or [f"{ROOT}/output/duel4_rear.manifest"])
