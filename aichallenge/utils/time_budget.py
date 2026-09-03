#!/usr/bin/env python3
"""420 秒までの時間予算をどこで使っているか（§46・2026-09-03）。

    python3 aichallenge/utils/time_budget.py <manifest> [...] [--cut 420]

【なぜ要るか】決勝の打ち切りは **420 秒**（§45）。旧土俵のデータを切り直すと未完走が
0.7%→5.0% に跳ね、p90 が 395 秒＝**余裕 25 秒**しかなかった。主指標は完走順なので、
「裾を削る」は順位を直接動かす枝になりうる。**まず裾がどこで作られるかを分ける。**

分け方（速度の帯で排他に分ける・合計＝総秒）:
    走行  v>=4.0     … まともに走っている
    這い  1.0<=v<4.0 … 罰の速度制限か、詰まっているか
    停止  v<1.0      … 止まっている（壁際・脱出・膠着）
そのうえで **裾（総秒の上位 25%）と中央値の本**で各成分を比べ、**どれが裾を作るか**を出す。

⚠️ 罰の「件数」ではなく**秒**で見る（連鎖で件数は膨らむ・[[three_cars_clean_four_cars_break]]）。
⚠️ 速度は bag（`_track.npz`）から。罰の秒は result json から。両者は独立な出どころ。
"""
import json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
from lap1_grid import track_cached

ROOT = "/home/mizuno/aichallenge-racingkart"


def one_car(run, slot):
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
    t, v = t[k0:], v[k0:]
    dt = np.clip(np.diff(t, append=t[-1]), 0.0, 0.2)
    run_s = float(dt[v >= 4.0].sum())
    crawl_s = float(dt[(v >= 1.0) & (v < 4.0)].sum())
    stop_s = float(dt[v < 1.0].sum())
    ev = j.get("penalty_events", [])
    return dict(tot=float(j["total_lap_time"]), laps=int(j["lap_count"]),
                praw=int(j["penalty_count"]),
                pen=float(sum(e.get("duration", 0.0) for e in ev)),
                wall=float(sum(e.get("duration", 0.0) for e in ev
                               if e.get("kind") == "wall")),
                run=run_s, crawl=crawl_s, stop=stop_s)


def main(mfs, cut):
    rows = []
    for mf in mfs:
        for ln in open(mf):
            p = ln.rstrip("\n").split("\t")
            if len(p) < 6:
                continue
            hz = [float(q) for q in p[6].replace("hz=", "").split() if q not in ("?", "")]
            if hz and min(hz) < 29.0:
                continue
            slots = {int(c.split("=")[0][1]): c.split("=")[1] for c in p[2:6]}
            for s in (1, 2, 3, 4):
                r = one_car(p[1], s)
                if r:
                    r["arm"] = slots[s]
                    rows.append(r)
    if not rows:
        print("データ無し"); return
    tot = np.array([r["tot"] for r in rows])
    dnf = sum(1 for r in rows if r["laps"] < 6 or r["tot"] > cut)
    print(f"== {len(rows)} 台   打ち切り {cut:.0f} 秒\n")
    print(f"  総秒  中央 {np.median(tot):6.1f}   p75 {np.percentile(tot,75):6.1f}"
          f"   p90 {np.percentile(tot,90):6.1f}   最悪 {tot.max():6.1f}")
    print(f"  ★未完走（6 周未満 or {cut:.0f} 秒超）  {dnf}/{len(rows)}"
          f"  ({100*dnf/len(rows):.1f}%)")
    print(f"  余裕（{cut:.0f} − p90）  {cut-np.percentile(tot,90):+.1f} 秒\n")

    med = np.median(tot)
    tail = [r for r in rows if r["tot"] >= np.percentile(tot, 75)]
    mid = [r for r in rows if r["tot"] < np.percentile(tot, 75)]
    print(f"  {'成分':10}{'速い 3/4':>11}{'★裾 1/4':>11}{'差':>9}{'裾の増分の何%':>14}")
    keys = (("run", "走行 v>=4"), ("crawl", "這い 1-4"), ("stop", "停止 v<1"))
    d_tot = np.mean([r["tot"] for r in tail]) - np.mean([r["tot"] for r in mid])
    for k, lab in keys:
        a = np.mean([r[k] for r in mid]); b = np.mean([r[k] for r in tail])
        print(f"  {lab:10}{a:11.1f}{b:11.1f}{b-a:+9.1f}{100*(b-a)/max(d_tot,1e-9):13.0f}%")
    a = np.mean([r["tot"] for r in mid]); b = np.mean([r["tot"] for r in tail])
    print(f"  {'合計':10}{a:11.1f}{b:11.1f}{b-a:+9.1f}{100.0:13.0f}%")
    print()
    for k, lab in (("pen", "罰の秒（全部）"), ("wall", "うち壁"), ("praw", "罰の生件数")):
        a = np.mean([r[k] for r in mid]); b = np.mean([r[k] for r in tail])
        print(f"  {lab:16} 速い {a:7.1f}   裾 {b:7.1f}   差 {b-a:+7.1f}")

    arms = sorted({r["arm"] for r in rows})
    if len(arms) > 1:
        print(f"\n  腕別（{cut:.0f} 秒での未完走率）")
        print(f"  {'腕':8}{'n':>4}{'総秒中央':>10}{'p90':>8}{'未完走':>9}{'停止秒':>9}{'罰秒':>8}")
        for a_ in arms:
            r = [x for x in rows if x["arm"] == a_]
            tt = np.array([x["tot"] for x in r])
            d = sum(1 for x in r if x["laps"] < 6 or x["tot"] > cut)
            print(f"  {a_:8}{len(r):4d}{np.median(tt):10.1f}{np.percentile(tt,90):8.1f}"
                  f"{d:5d}/{len(r):<3}{np.mean([x['stop'] for x in r]):9.1f}"
                  f"{np.mean([x['pen'] for x in r]):8.1f}")


if __name__ == "__main__":
    # ⚠️ `--cut` の**値**も引数として拾ってしまう罠を踏んだ（"420" を manifest だと思って開いた）。
    #    フラグとその値を対で取り除く。
    argv = sys.argv[1:]
    cut, args = 420.0, []
    i = 0
    while i < len(argv):
        if argv[i] == "--cut" and i + 1 < len(argv):
            cut = float(argv[i + 1]); i += 2
        elif argv[i].startswith("--"):
            i += 1
        else:
            args.append(argv[i]); i += 1
    main(args or [f"{ROOT}/output/duel4_regression.manifest"], cut)
