#!/usr/bin/env python3
"""帯ごとの罰秒で腕を比べる（B1 の判定・2026-09-03）。

    python3 aichallenge/utils/band_penalty.py <manifest> [--band 30:60] [--merge]

【なぜ要るか】§32 で失点の帳簿を**勝敗**で作り直したら、負ける本の罰 27.3 s/台 のうち
**s=30-60 が 8.66 s（32%）**と単独最大だった。B1（線の右寄せ）はこの帯を直す処置なので、
判定の主指標は「**その帯の罰秒**」。⚠️ 「発進 0-15 秒の壁」はその部分集合（2.2 s）にすぎず、
主指標にすると的を 4 分の 1 に見誤る。

判定順（事前登録）:
    ① 対象帯の罰秒 −50% → ② 完走順（2 位以内）→ ③ 生の罰回数 → ④ 総秒

⚠️ 30 Hz 未満の本は除外。⚠️ 罰の位置は bag（`_track.npz`）＋ `race_time` で決める
（原点＝初めて 0.5 m/s を超えた時刻・[[wall_where3]] と同じ）。
"""
import glob, json, os, sys, statistics as st
from math import comb

import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map

ROOT = "/home/mizuno/aichallenge-racingkart"
S, X, Y, PSI, K = course_map.load_line()


def sign_test(d):
    d = [x for x in d if x != 0]
    n = len(d)
    k = sum(1 for x in d if x < 0)
    if n == 0:
        return 0, 0, 1.0
    p = sum(comb(n, i) for i in range(0, min(k, n - k) + 1)) * 2 / 2 ** n
    return k, n, min(1.0, p)


def collect(mf, band, merge):
    lo, hi = band
    races = {}
    excl = 0
    for ln in open(mf):
        p = ln.rstrip("\n").split("\t")
        if len(p) < 6:
            continue
        run = p[1]
        hz = [float(v) for v in p[6].replace("hz=", "").split() if v not in ("?", "")]
        if hz and min(hz) < 29.0:
            excl += 1
            continue
        slots = {}
        for c in p[2:6]:
            d, v = c.split("=")
            slots[int(d[1])] = v[:-1] if (merge and v.endswith("2")) else v
        rows, ok = [], True
        for s_ in (1, 2, 3, 4):
            jf = os.path.join(ROOT, "output", run, f"d{s_}-result-details.json")
            npz = os.path.join(ROOT, "output", run, f"d{s_}", "_track.npz")
            if not os.path.exists(jf):
                ok = False
                break
            j = json.load(open(jf))
            band_sec = float("nan")
            if os.path.exists(npz):
                z = np.load(npz)
                t, x, y, v = z["t"], z["x"], z["y"], z["v"]
                if len(t) and (v > 0.5).any():
                    t0 = float(t[int(np.argmax(v > 0.5))])
                    band_sec = 0.0
                    for e in j["penalty_events"]:
                        k = int(max(0, min(np.searchsorted(t, t0 + e["race_time"]), len(t) - 1)))
                        i = int(np.argmin((X - x[k]) ** 2 + (Y - y[k]) ** 2))
                        if lo <= float(S[i]) < hi:
                            band_sec += e.get("duration", 0.0)
            rows.append((s_, j, band_sec))
        if not ok or len(rows) < 4:
            continue
        order = sorted(rows, key=lambda r: (-r[1]["lap_count"], r[1]["total_lap_time"]))
        pos = {r[0]: i + 1 for i, r in enumerate(order)}
        d = {}
        for s_, j, bs in rows:
            d.setdefault(slots[s_], []).append(dict(
                pos=pos[s_], tot=j["total_lap_time"], praw=j["penalty_count"],
                laps=j["lap_count"], band=bs,
                pen=sum(e.get("duration", 0.0) for e in j["penalty_events"])))
        races[run] = d
    return races, excl


def main(mf, band, merge):
    races, excl = collect(mf, band, merge)
    if not races:
        print("有効なレースが無い"); return
    arms = sorted({a for d in races.values() for a in d})
    print(f"== {os.path.basename(mf)}  {len(races)} レース（除外 {excl}）  帯 s={band[0]}-{band[1]}\n")
    print(f"{'腕':8}{'n':>4}{'★帯の罰秒':>11}{'罰の総秒':>10}{'平均順位':>9}"
          f"{'2位以内':>9}{'罰回数計':>9}{'総秒中央':>10}{'未完走':>7}")
    for a in arms:
        r = [x for d in races.values() for x in d.get(a, [])]
        b = [x["band"] for x in r if x["band"] == x["band"]]
        print(f"{a:8}{len(r):4d}{(st.mean(b) if b else float('nan')):11.2f}"
              f"{st.mean(x['pen'] for x in r):10.1f}{st.mean(x['pos'] for x in r):9.2f}"
              f"{sum(1 for x in r if x['pos']<=2):5d}/{len(r):<3}"
              f"{sum(x['praw'] for x in r):9d}{st.median(x['tot'] for x in r):10.1f}"
              f"{sum(1 for x in r if x['laps']<6):7d}")
    if len(arms) == 2:
        a, b = arms
        print(f"\n対の比較（同じレース内・{b} − {a}）")
        for key, lab, u in (("band", "① 帯の罰秒", "s"), ("pos", "② 平均順位", ""),
                            ("praw", "③ 生の罰回数", ""), ("tot", "④ 総秒", "s")):
            d = []
            for v in races.values():
                if a in v and b in v:
                    xa = [q[key] for q in v[a] if q[key] == q[key]]
                    xb = [q[key] for q in v[b] if q[key] == q[key]]
                    if xa and xb:
                        d.append(st.mean(xb) - st.mean(xa))
            if not d:
                continue
            k, n, pv = sign_test(d)
            print(f"  {lab:12} 中央 {st.median(d):+7.2f}{u:1}  平均 {st.mean(d):+7.2f}{u:1}"
                  f"  {b} が小さい本 {k}/{n}  p={pv:.3f}")
        base_band = st.mean([x["band"] for d in races.values() for x in d.get(a, [])
                             if x["band"] == x["band"]] or [0])
        print(f"\n合格線: 帯の罰秒が {base_band:.2f} → {base_band/2:.2f} s 以下（−50%）"
              f"／②③④が悪化しないこと")


if __name__ == "__main__":
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    bd = "30:60"
    for i, x in enumerate(sys.argv):
        if x == "--band" and i + 1 < len(sys.argv):
            bd = sys.argv[i + 1]
    lo, hi = (float(v) for v in bd.split(":"))
    main(args[0] if args else f"{ROOT}/output/duel4_line_f29.manifest",
         (lo, hi), "--merge" in sys.argv)
