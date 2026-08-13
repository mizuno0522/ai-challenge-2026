#!/usr/bin/env python3
"""夜間バッチ A/B の集計。翌朝これだけ見れば判定できる状態にする。

なぜ「嵌まる確率」を主指標にするか
----------------------------------
2026-08-13 の実測: 同一設定・ゴースト固定でも罰秒は 5.0 / 84.4 / 258.6 と **50倍**
振れる。分布は連続ではなく **「壁に嵌まったか否か」の二値**で、嵌まらなければ
罰秒5.0・6周で走れる（今日の全走行で最良）。

    嵌まると 258.6（罰件は10件のまま 1件25.9秒＝張り付いて出られない）
    嵌まらないと 5.0

したがって中央値の差を見るより **嵌まる確率の差**を見るほうが感度が高い。
二値なら Fisher の正確確率が使え、必要標本も小さくて済む。
罰秒の中央/平均も併記するが、判定は嵌まる確率を主に置く。

使い方:
    python3 aichallenge/utils/night_report.py output/night_YYYYmmdd-HHMMSS.manifest
    python3 aichallenge/utils/night_report.py <manifest> --wedge 120
"""
import argparse
import math
import statistics
import sys
from collections import defaultdict


def read(path):
    rows = []
    for ln in open(path):
        if ln.startswith("#") or not ln.strip():
            continue
        f = ln.rstrip("\n").split("\t")
        # ⚠️【列の揺れを吸収する・2026-08-14】night_ab.sh は罰秒と罰件を1変数で
        #    受けてタブ区切りに埋め込むため、"13.5 2" のように**1列に空白区切りで
        #    2値**が入る（9列のつもりが8列）。朝に集計が空振りしないよう、
        #    読む側で両形式を受ける。走行中の manifest は書き換えない。
        if len(f) >= 6 and " " in f[5].strip():
            a, b = f[5].split(None, 1)
            f = f[:5] + [a, b] + f[6:]
        if len(f) < 8:
            continue
        arm, run, hz, hzbad, laps, pen, penn, valid = f[:8]
        try:
            rows.append(dict(arm=arm, run=run,
                             hz=float(hz) if hz not in ("-", "") else float("nan"),
                             hzbad=int(hzbad) if hzbad.isdigit() else 99,
                             laps=int(laps) if laps.isdigit() else 0,
                             pen=float(pen) if pen not in ("-", "") else float("nan"),
                             penn=int(penn) if penn.isdigit() else -1,
                             valid=(valid == "YES")))
        except ValueError:
            continue
    return rows


def fisher(a, b, c, d):
    """2x2 の両側 p。a,b = 群1の(嵌まった,嵌まらない)、c,d = 群2。"""
    from math import comb
    n = a + b + c + d
    if min(a + b, c + d, a + c, b + d) == 0:
        return 1.0
    obs = comb(a + b, a) * comb(c + d, c) / comb(n, a + c)
    p = 0.0
    for i in range(0, min(a + b, a + c) + 1):
        j = a + c - i
        if j < 0 or j > c + d:
            continue
        pr = comb(a + b, i) * comb(c + d, j) / comb(n, a + c)
        if pr <= obs + 1e-12:
            p += pr
    return min(1.0, p)


def mannwhitney(x, y):
    """U と正規近似の両側 p。"""
    n1, n2 = len(x), len(y)
    if n1 == 0 or n2 == 0:
        return float("nan"), 1.0
    u = sum(1 for a in x for b in y if a < b) + 0.5 * sum(1 for a in x for b in y if a == b)
    mu = n1 * n2 / 2.0
    sd = math.sqrt(n1 * n2 * (n1 + n2 + 1) / 12.0)
    if sd == 0:
        return u, 1.0
    z = (u - mu) / sd
    p = 2 * (1 - 0.5 * (1 + math.erf(abs(z) / math.sqrt(2))))
    return u, p


def need_n(sd, diff):
    """その差を両側5%・検出力80%で見るのに要る各アームの本数。"""
    if diff <= 0 or sd <= 0:
        return float("inf")
    return 2 * ((1.96 + 0.84) * sd / diff) ** 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("--wedge", type=float, default=120.0,
                    help="罰秒がこれを超えたら『嵌まった』とみなす[s]（既定120）")
    ap.add_argument("--all", action="store_true", help="無効な走行も含める")
    a = ap.parse_args()

    rows = read(a.manifest)
    if not rows:
        print("走行が読めない")
        return
    use = rows if a.all else [r for r in rows if r["valid"]]
    ninv = len(rows) - len([r for r in rows if r["valid"]])
    print(f"走行 {len(rows)} 本（無効 {ninv} 本を{'含む' if a.all else '除外'}）"
          f"  嵌まりの閾値 {a.wedge:.0f}s")

    by = defaultdict(list)
    for r in use:
        by[r["arm"]].append(r)

    stats = {}
    print(f"\n{'arm':4s}{'n':>4s}{'罰秒中央':>9s}{'平均':>8s}{'最悪':>8s}"
          f"{'嵌まり率':>9s}{'6周':>6s}{'周回中央':>9s}")
    for arm in sorted(by):
        rs = by[arm]
        pen = [r["pen"] for r in rs if r["pen"] == r["pen"]]
        if not pen:
            continue
        wedged = sum(1 for p in pen if p > a.wedge)
        six = sum(1 for r in rs if r["laps"] >= 6)
        stats[arm] = dict(pen=pen, wedged=wedged, n=len(pen))
        print(f"{arm:4s}{len(pen):4d}{statistics.median(pen):9.1f}"
              f"{statistics.mean(pen):8.1f}{max(pen):8.1f}"
              f"{100.0*wedged/len(pen):8.0f}%{six:6d}"
              f"{statistics.median([r['laps'] for r in rs]):9.1f}")

    if len(stats) == 2:
        (na, sa), (nb, sb) = sorted(stats.items())
        print(f"\n===== {na} → {nb}")
        # 主指標: 嵌まる確率（二値なので Fisher）
        pw = fisher(sa["wedged"], sa["n"] - sa["wedged"],
                    sb["wedged"], sb["n"] - sb["wedged"])
        print(f"  **嵌まり率 {100.0*sa['wedged']/sa['n']:.0f}% → "
              f"{100.0*sb['wedged']/sb['n']:.0f}%**   Fisher 両側 p = {pw:.3f}"
              f"   {'有意' if pw < 0.05 else '有意でない'}")
        u, pm = mannwhitney(sa["pen"], sb["pen"])
        print(f"  罰秒       中央 {statistics.median(sa['pen']):.1f} → "
              f"{statistics.median(sb['pen']):.1f}   U={u:.0f} 両側 p = {pm:.3f}"
              f"   {'有意' if pm < 0.05 else '有意でない'}")
        # まだ足りないなら、あと何本要るかを出す
        allpen = sa["pen"] + sb["pen"]
        sd = statistics.stdev(allpen) if len(allpen) > 1 else 0.0
        d = abs(statistics.median(sa["pen"]) - statistics.median(sb["pen"]))
        if pm >= 0.05 and d > 0:
            print(f"  → 観測σ {sd:.1f} で この差({d:.0f}s)を見るには"
                  f" 各アーム {need_n(sd, d):.0f} 本が要る"
                  f"（いま {sa['n']} / {sb['n']}）")
    elif len(stats) == 1:
        arm, s = next(iter(stats.items()))
        pen = s["pen"]
        sd = statistics.stdev(pen) if len(pen) > 1 else 0.0
        print(f"\n===== ばらつきの測定（単一設定 {len(pen)} 本）")
        print(f"  罰秒 σ = {sd:.1f}   嵌まり率 {100.0*s['wedged']/s['n']:.0f}%")
        pen_s = sorted(pen)
        print(f"  分位: p10 {pen_s[len(pen_s)//10]:.1f} / "
              f"中央 {statistics.median(pen_s):.1f} / "
              f"p90 {pen_s[9*len(pen_s)//10]:.1f}")
        for diff in (30, 50, 80, 120):
            print(f"    {diff:3d}s の差を検出: 各アーム {need_n(sd, diff):.0f} 本")

    print("\n  ⚠️ 判定は**生の罰秒 Mann-Whitney** を主に置く（2026-08-14 に嵌まり率から変更）。")
    print("     40走行で分布は**単峰＋長い右裾＝対数正規**と判明（平均/中央 生1.93→log1.01）。")
    print("     二値ではないので嵌まり率は情報を捨てており、50秒差の検出に")
    print("     生25本 / log31本 に対し **嵌まり率は101本**を要する。")
    print("  ⚠️ 無効走行は制御周期で切っている（全窓の中央と30Hz未満の窓数）。")


if __name__ == "__main__":
    main()
