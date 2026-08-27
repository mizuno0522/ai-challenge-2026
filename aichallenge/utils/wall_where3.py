#!/usr/bin/env python3
"""壁の罰の s 分布（2026-08-28・4版目。前3版は対照で落ちた）。

    ARMS='new:RUN1,RUN2 base:RUN3' python3 aichallenge/utils/wall_where3.py

【落ちた3版とその理由】必ず読むこと。
  1. 速度が罰値 1.39 m/s に張り付いた窓を罰とみなす
     → **68% が壁まで 1.0m 以上空いていた**。4台の交通では車が常に這っており、
        這う速度が 1.39 近傍を通る。**被覆率（検出数 対 罰件数）は取りこぼししか
        見ず、誤検出を素通しする。**
  2. その張り付きを錨に時計合わせ → 同じ理由で **τ が決まらない**
  3. ラップ境界（s の巻き戻り）を錨に → **残差 6-82秒**。脱出の後退がスタート
     ラインを逆に跨ぐので巻き戻り数がラップ数と一致しない。**罰の多い走行ほど壊れる**

【この版】原点 = **初めて 0.5 m/s を超えた時刻**（グリッド解放）。罰の `race_time` を
そのまま足す。★対照は「**同じ走行の無作為時刻と比べて壁に近いか**」:

    罰の時刻   n=154  クリアランス中央 **1.27m**  <0.85m **32%**
    無作為     n=960              1.71m          7%      Mann-Whitney p=2.8e-23

⚠️ 接触閾値は **0.85m**（[[wall_overlap_is_not_the_corridor]]・個数照合で決定）。
   占有格子の 0 は物理的な壁ではない。「0.3m 未満なら壁」は誤り。
⚠️ 合わせの残差は 1-2 秒＝ **7-14m の位置誤差**。**10m ビンは細かすぎる。30m で読む。**
"""
import glob, json, os, sys
import numpy as np
sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
import wall_where as W
from corner_safety import _clearance as _clr

S, X, Y, PSI, K = course_map.load_line()
BIN = 30
BANDS = ((58, 78, "通れない帯"), (115, 125, "線が壁に寄る"),
         (148, 167, "通れない帯"), (195, 205, "線が壁に寄る"), (264, 293, "通れない帯"))


def corners_clr(x, y, psi, k):
    cs, sn = np.cos(psi[k]), np.sin(psi[k])
    return min(float(_clr(np.array([x[k] + dx*cs - dy*sn]),
                          np.array([y[k] + dx*sn + dy*cs]))[0])
               for dx, dy in ((1.0, .65), (1.0, -.65), (-.6, .65), (-.6, -.65)))


def collect(runs):
    ss, cl = [], []
    for r in runs:
        run = r if "/" in r else "output/" + r
        for p in sorted(glob.glob(os.path.join(run, "d*-result-details.json"))):
            car = os.path.basename(p).split("-")[0]
            walls = [e for e in json.load(open(p)).get("penalty_events", [])
                     if e.get("kind") == "wall"]
            if not walls:
                continue
            tr = W.track(os.path.join(run, car))
            if tr is None:
                continue
            t, x, y, v = tr
            psi = np.arctan2(np.gradient(y), np.gradient(x))
            t0 = t[int(np.argmax(v > 0.5))]
            for e in walls:
                k = max(0, min(int(np.searchsorted(t, t0 + e["race_time"])), len(t) - 1))
                ss.append(float(S[int(np.argmin((X - x[k])**2 + (Y - y[k])**2))]))
                cl.append(corners_clr(x, y, psi, k))
    return np.array(ss), np.array(cl)


for part in os.environ.get("ARMS", "").split():
    lab, runs = part.split(":", 1)
    a, c = collect(runs.split(","))
    if not len(a):
        print(f"\n### {lab}  該当なし"); continue
    print(f"\n### {lab}   壁の罰 {len(a)} 件"
          f"   ★対照 クリアランス中央 {np.median(c):.2f}m / <0.85m {100*(c<0.85).mean():.0f}%")
    for lo in range(0, 360, BIN):
        n = int(((a >= lo) & (a < lo + BIN)).sum())
        if not n:
            continue
        mark = next((f"  ← {nm} {p0}-{p1}" for p0, p1, nm in BANDS
                     if lo < p1 and lo + BIN > p0), "")
        print(f"  s{lo:3d}-{lo+BIN:3d} {n:3d} ({100*n/len(a):4.1f}%) {'*'*min(n,40)}{mark}")
    inb = sum(1 for s0 in a if any(p0 <= s0 < p1 for p0, p1, _ in BANDS))
    print(f"  既知の帯に入る割合 {100*inb/len(a):.0f}%（{inb}/{len(a)}）")
