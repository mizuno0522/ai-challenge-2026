#!/usr/bin/env python3
"""壁の罰の秒を「止まったまま積算された分」と「走りながら擦った分」に割る（P2 の計器・2026-09-02）。

    python3 aichallenge/utils/stopped_wall.py [manifest] [--merge]

【なぜ要るか】4 台 106 レースの走行ゼロ解析で、壁の罰 181 秒のうち **102 秒（56%）が
v<1 m/s のまま積算された秒**だった（§26.4）。P2 の合格線は「停止中に積算された壁秒 −50%」なので、
**版ごとにこの秒を出せる計器**が要る。`duel4_report.py` は result JSON しか読まないため（速度が無い）、
bag の軌跡を使うこちらで測る。

【測り方】罰イベントは `race_time`（発生時刻）と `duration`（秒）を持つ。各イベントについて
`[t0+race_time, t0+race_time+duration]` の窓を軌跡の速度で刻み、**v<1 m/s だった時間の割合**を
その罰秒に掛けて「停止中の秒」とする。t0 = 初めて 0.5 m/s を超えた時刻（グリッド解放）。

⚠️ 罰は速度制限として科されるので、**罰中は遅いのが当たり前**。ここで見たいのは「罰速度で走れている」
   のか「そもそも動いていない」のかの区別なので、閾値は罰速度（≈1.39 m/s）より下の **1.0 m/s** に置く。
⚠️ 30 Hz 未満の本は除外する（`duel4_report.py` と同じ規律）。
"""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
from lap1_grid import track_cached

ROOT = "/home/mizuno/aichallenge-racingkart"
STOPPED = 1.0     # これ未満を「止まっている」とする（罰速度 1.39 より下）


def split_seconds(t, v, t0, ev):
    """(全罰秒, 停止中の秒, 事象数, 停止のまま終わった事象数) を種類ごとに返す。"""
    tot = stop = 0.0
    n = nstop = 0
    for e in ev:
        d = float(e.get("duration", 0.0))
        if d <= 0:
            continue
        a, b = t0 + e["race_time"], t0 + e["race_time"] + d
        lo, hi = int(np.searchsorted(t, a)), int(np.searchsorted(t, b))
        lo = max(0, min(lo, len(t) - 1)); hi = max(lo + 1, min(hi, len(t)))
        frac = float((v[lo:hi] < STOPPED).mean()) if hi > lo else 0.0
        tot += d; stop += d * frac
        n += 1; nstop += 1 if frac > 0.5 else 0
    return tot, stop, n, nstop


def main(mf, merge):
    arms = {}
    used = skipped = 0
    for ln in open(mf):
        p = ln.rstrip("\n").split("\t")
        if len(p) < 6:
            continue
        run = p[1]
        slots = {}
        for c in p[2:6]:
            d, v = c.split("=")
            slots[int(d[1])] = v[:-1] if (merge and v.endswith("r")) else v
        hz = [float(x) for x in p[6].replace("hz=", "").split() if x not in ("?", "")]
        if hz and min(hz) < 29.0:
            skipped += 1; continue
        got = 0
        for slot in (1, 2, 3, 4):
            f = os.path.join(ROOT, "output", run, f"d{slot}-result-details.json")
            tr = track_cached(os.path.join(ROOT, "output", run, f"d{slot}"))
            if not os.path.exists(f) or tr is None:
                continue
            t, x, y, v = tr
            if not len(t) or not (v > 0.5).any():
                continue
            t0 = float(t[int(np.argmax(v > 0.5))])
            ev = json.load(open(f)).get("penalty_events", [])
            a = arms.setdefault(slots[slot], dict(tot=0.0, stop=0.0, n=0, nstop=0,
                                                  l1tot=0.0, l1stop=0.0, cars=0))
            w = [e for e in ev if e.get("kind") == "wall"]
            tot, stop, n, nstop = split_seconds(t, v, t0, w)
            a["tot"] += tot; a["stop"] += stop; a["n"] += n; a["nstop"] += nstop
            lt, ls, _, _ = split_seconds(t, v, t0, [e for e in w if e.get("lap") == 1])
            a["l1tot"] += lt; a["l1stop"] += ls; a["cars"] += 1
            got += 1
        if got:
            used += 1

    if not arms:
        print("bag のそろったレースが無い"); return
    print(f"== 壁の罰の秒の内訳  {used} レース（周期で除外 {skipped} 本）"
          + ("  ※末尾 r の腕を畳んだ" if merge else ""))
    print(f"   閾値 v<{STOPPED} m/s を「止まっている」とする\n")
    print(f"{'版':7}{'台数':>5}{'壁の罰秒':>10}{'うち停止中':>12}{'割合':>7}"
          f"{'事象':>6}{'停止型':>7}{'lap1の壁秒':>12}{'うち停止中':>12}")
    for k in sorted(arms, key=lambda k: arms[k]["stop"]):
        a = arms[k]
        r = 100 * a["stop"] / a["tot"] if a["tot"] else 0
        print(f"{k:7}{a['cars']:5d}{a['tot']:10.1f}{a['stop']:12.1f}{r:6.0f}%"
              f"{a['n']:6d}{a['nstop']:7d}{a['l1tot']:12.1f}{a['l1stop']:12.1f}")
    print("\n   「停止型」＝罰の窓の半分以上を v<1 で過ごした事象。"
          "\n   P2 の合格線は『停止中に積算された壁秒 −50%』。この列で読む。")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    main(args[0] if args else f"{ROOT}/output/duel4_t8vs15.manifest",
         "--merge" in sys.argv[1:])
