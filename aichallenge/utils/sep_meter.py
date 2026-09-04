#!/usr/bin/env python3
"""相手との分離を腕ごとに測る（N3 の機構指標・2026-09-04・台帳 §52）。

    python3 aichallenge/utils/sep_meter.py <manifest> [--treat V2X]

【なぜ要るか】V2X 遅延補償が直すのは「相手位置の 1.4 m のずれ」。効くなら
**同じ速度のまま**相手との分離が改善するはず。逆に、分離が改善しても総秒が悪化するなら
それは臆病化（利用者の指摘・09-04 21:00）。この計器は機構側だけを測る。
判定は judge_ab.py（総秒・完走順）と**必ず対で**読むこと。

出すもの（腕ごと・台ごとに集計）:
  ・相手との中心間距離の最小（発進 20 秒以降＝グリッドの近接を除く）
  ・接触帯（<1.85 m）に居た秒 ／ 危険帯（<2.5 m）に居た秒
  ・crash 罰の件数（結果 json・遅延が直接効く先）
⚠️ 中心間 1.85 m は実測の接触距離（[[abeam_stall_is_contact_penalty]]）。
"""
import json, os, sys
import numpy as np
sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
from lap1_grid import load_run
ROOT = "/home/mizuno/aichallenge-racingkart"
SKIP = 20.0     # 発進からこの秒数は除く（グリッドの近接）
CONTACT, DANGER = 1.85, 2.5


def one(run):
    d = os.path.join(ROOT, "output", run)
    cars = load_run(d)
    if len(cars) < 4:
        return None
    out = {}
    for me in (1, 2, 3, 4):
        t, x, y, v, _, t0 = cars[me]
        k0 = int(np.searchsorted(t, t0 + SKIP))
        if k0 >= len(t) - 10:
            continue
        best = np.full(len(t) - k0, 9e9)
        for o in (1, 2, 3, 4):
            if o == me:
                continue
            t2, x2, y2, _, _, _ = cars[o]
            idx = np.clip(np.searchsorted(t2, t[k0:]), 0, len(t2) - 1)
            best = np.minimum(best, np.hypot(x[k0:] - x2[idx], y[k0:] - y2[idx]))
        dt = np.clip(np.diff(t[k0:], append=t[-1]), 0.0, 0.2)
        crash = 0
        f = os.path.join(d, f"d{me}-result-details.json")
        if os.path.exists(f):
            crash = sum(1 for e in json.load(open(f)).get("penalty_events", [])
                        if e.get("kind") == "crash")
        out[me] = dict(minsep=float(best.min()),
                       s_contact=float(dt[best < CONTACT].sum()),
                       s_danger=float(dt[best < DANGER].sum()), crash=crash)
    return out


def main(mfs):
    per = {}
    for mf in mfs:
        for ln in open(mf):
            p = ln.rstrip("\n").split("\t")
            if len(p) < 6:
                continue
            hz = [float(q) for q in p[6].replace("hz=", "").split()
                  if q not in ("?", "")] if len(p) > 6 else []
            if not hz or min(hz) < 29.0:
                continue
            slots = {int(c.split("=")[0][1]): c.split("=")[1] for c in p[2:6]}
            r = one(p[1])
            if not r:
                continue
            for s_, v in r.items():
                per.setdefault(slots[s_], []).append(v)
    print(f"{'腕':8}{'n':>4}{'最接近 中央':>12}{'p10':>7}{'<1.85m秒/台':>12}{'<2.5m秒/台':>11}{'crash/台':>9}")
    for a in sorted(per):
        r = per[a]
        ms = [x["minsep"] for x in r]
        print(f"{a:8}{len(r):4d}{np.median(ms):12.2f}{np.percentile(ms,10):7.2f}"
              f"{np.mean([x['s_contact'] for x in r]):12.2f}"
              f"{np.mean([x['s_danger'] for x in r]):11.2f}"
              f"{np.mean([x['crash'] for x in r]):9.2f}")
    print("\n⚠️ この表だけで判定しない。総秒・完走順（judge_ab.py）と対で読む。"
          "分離が改善して総秒が悪化なら臆病化＝不採用。")


if __name__ == "__main__":
    main([a for a in sys.argv[1:] if not a.startswith("--")]
         or [f"{ROOT}/output/duel4_v2x.manifest"])
