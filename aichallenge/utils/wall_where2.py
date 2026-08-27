#!/usr/bin/env python3
"""壁の罰が**どの s** で起きたかを、罰の記録と mcap を時計合わせして出す。

    ARMS='new:RUN1,RUN2 base:RUN3' python3 aichallenge/utils/wall_where2.py

【なぜ書き直したか・2026-08-28】初版は「速度が罰値 1.39 m/s に張り付いた窓」を
罰とみなしたが、**4台の交通では車が頻繁に這っており、這う速度がそこを通る**。
実測: 検出 131 件の **68% が壁まで 1.0m 以上空いていた**＝罰ではない徐行。
被覆率（検出数 対 罰の件数）は 72-94% で一致していたので気づけなかった。
**被覆は取りこぼしを見るだけで、誤検出を見ない。**

新方式: `penalty_events` の `race_time` と mcap の時計のずれ τ を**走行ごとに推定**し
（罰の開始が「速度が 1.39 近傍へ落ちた点」と最もよく合う τ を探す）、`kind=="wall"`
の事象だけを使う。★**合った罰の割合が対照**（低ければその走行は捨てる）。
"""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
import wall_where as W          # track() を再利用
from corner_safety import _clearance as _clr

S, X, Y, PSI, K = course_map.load_line()
BANDS = ((58, 78, "通れない帯"), (70, 80, "線が壁に寄る"), (115, 125, "線が壁に寄る"),
         (148, 167, "通れない帯"), (195, 205, "線が壁に寄る"), (264, 293, "通れない帯"))


def fit_tau(t, x, y, laps):
    """レース時計 → mcap 時計 のずれ τ を**ラップ境界**で合わせる。

    ⚠️【2026-08-28 に2回失敗】罰の速度（1.39 m/s 固定）を錨にしてはいけない。
       4台の交通では車が常に這っていて 1.39 近傍のサンプルが大量にあるので、
       どの τ でもそこそこ当たり **τ が決まらない**（測位した点の壁クリアランスが
       中央 1.3m ＝ 壁ではない場所を指していた）。
    **罰と無関係な錨**を使う: 判定システムの `laps` の累積がレース時計での
    スタートライン通過時刻、mcap 側は参照線への投影 s の巻き戻り。
    ★戻り値の残差が対照（大きければその車は捨てる）。
    """
    if not laps or len(t) < 100:
        return None, 9e9
    sp = np.empty(len(x))
    for i in range(len(x)):
        sp[i] = S[int(np.argmin((X - x[i]) ** 2 + (Y - y[i]) ** 2))]
    d = np.diff(sp)
    wrap = t[1:][d < -S[-1] / 2.0]                 # mcap 時計での通過時刻
    cross = np.cumsum(laps)                        # レース時計での通過時刻
    n = min(len(wrap), len(cross))
    if n < 3:
        return None, 9e9
    diff = wrap[:n] - cross[:n]
    tau = float(np.median(diff))
    return tau, float(np.max(np.abs(diff - tau)))  # 残差の最大


def main():
    for part in os.environ.get("ARMS", "").split():
        lab, runs = part.split(":", 1)
        ss, tot, matched, dropped = [], 0, 0, []
        for r in runs.split(","):
            run = r if "/" in r else "output/" + r
            for p in sorted(glob.glob(os.path.join(run, "d*-result-details.json"))):
                car = os.path.basename(p).split("-")[0]
                ev = [e for e in json.load(open(p)).get("penalty_events", [])]
                walls = [e for e in ev if e.get("kind") == "wall"]
                if not walls:
                    continue
                tr = W.track(os.path.join(run, car))
                if tr is None:
                    continue
                t, x, y, v = tr
                laps = json.load(open(p)).get("laps", [])
                tau, resid = fit_tau(t, x, y, laps)
                tot += len(walls)
                if tau is None or resid > 3.0:     # ★対照: ラップ境界の残差 3秒超は捨てる
                    dropped.append(f"{os.path.basename(run)}/{car}(残差{resid:.1f}s)")
                    continue
                matched += len(walls)
                psi = np.arctan2(np.gradient(y), np.gradient(x))
                for e in walls:
                    k = int(np.searchsorted(t, e["race_time"] + tau))
                    k = max(0, min(k, len(t) - 1))
                    j = int(np.argmin((X - x[k]) ** 2 + (Y - y[k]) ** 2))
                    # ★測位の対照: 本物の壁なら4隅のどれかが 0 に近いはず。
                    cs, sn = np.cos(psi[k]), np.sin(psi[k])
                    cl = min(float(_clr(np.array([x[k] + dx*cs - dy*sn]),
                                        np.array([y[k] + dx*sn + dy*cs]))[0])
                             for dx, dy in ((1.0, .65), (1.0, -.65), (-.6, .65), (-.6, -.65)))
                    ss.append((float(S[j]), cl))
        print(f"\n### {lab}   壁の罰 {tot} 件中 **{matched} 件**を測位"
              f"（時計が合わず捨てた車: {len(dropped)}）")
        if dropped:
            print("  捨てた:", " ".join(dropped[:6]))
        if not ss:
            print("  該当なし"); continue
        a = np.array([r[0] for r in ss]); cl = np.array([r[1] for r in ss])
        for lo in range(0, 350, 10):
            n = int(((a >= lo) & (a < lo + 10)).sum())
            if not n:
                continue
            mark = next((f"  ← {nm} {p0}-{p1}" for p0, p1, nm in BANDS
                         if lo < p1 and lo + 10 > p0), "")
            print(f"  s{lo:3d}-{lo+10:3d} {n:3d} {'*'*min(n,40)}{mark}")
        inb = sum(1 for s0 in a if any(p0 <= s0 < p1 for p0, p1, _ in BANDS))
        print(f"  既知の帯に入る割合 {100*inb/len(a):.0f}%（{inb}/{len(a)}）")
        print(f"  ★測位の対照: 4隅クリアランス 中央 {np.median(cl):.2f}m  "
              f"<0.30m {100*(cl<0.30).mean():.0f}%  <0.60m {100*(cl<0.60).mean():.0f}%")


if __name__ == "__main__":
    main()
