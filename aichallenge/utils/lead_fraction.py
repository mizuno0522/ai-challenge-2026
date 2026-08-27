#!/usr/bin/env python3
"""4台走行の**先頭率**を出し、罰を層別する（2026-08-28）。

    python3 aichallenge/utils/lead_fraction.py output/RUN [...]

【なぜ要るか】AWSIM は先頭車に加速度ハンディを課す（`--handicap on` が既定・
`config.yaml:160`）。先頭にいる間は終端速度が **6.86 m/s** に落ちる
（[[leader_handicap_caps_speed_at_6_86]]）。＝ **先頭時と非先頭時のラップ・
罰は比較できない。** `ay_max` の効果も先頭時は消える（v_target 7.4/8.45 は
どちらも 6.86 より上なので速度は 6.86 で決まる）。

順位は全車の**累積進行距離**から作る。参照線への投影 s に周回×周長を足す。
⚠️ 脱出の後退でスタートラインを逆に跨ぐと巻き戻り検出が壊れるので、
   s の差が半周を超えた時だけ周回を進め、**後退方向の跨ぎは戻す**。
"""
import glob, json, os, sys
import numpy as np
sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map, wall_where as W

S, X, Y, PSI, K = course_map.load_line()
L = float(S[-1])


def progress(x, y):
    sp = np.empty(len(x))
    for i in range(len(x)):
        sp[i] = S[int(np.argmin((X - x[i]) ** 2 + (Y - y[i]) ** 2))]
    lap = np.zeros(len(sp))
    d = np.diff(sp)
    lap[1:] = np.cumsum(np.where(d < -L/2, 1, np.where(d > L/2, -1, 0)))
    return sp + lap * L


def main(runs):
    print(f"{'走行':<16} {'車':<4} {'先頭率':>7} {'罰':>4} {'壁':>4} "
          f"{'先頭時の罰':>10} {'非先頭の罰':>10}")
    agg = {}
    for run in runs:
        cars, data = [], {}
        for p in sorted(glob.glob(os.path.join(run, "d*-result-details.json"))):
            car = os.path.basename(p).split("-")[0]
            tr = W.track(os.path.join(run, car))
            if tr is None:
                continue
            t, x, y, v = tr
            data[car] = dict(t=t, prog=progress(x, y),
                             t0=t[int(np.argmax(v > 0.5))],
                             ev=json.load(open(p)).get("penalty_events", []))
            cars.append(car)
        if len(cars) < 2:
            continue
        # 共通の時間格子で順位を作る
        t0 = max(data[c]["t"][0] for c in cars); t1 = min(data[c]["t"][-1] for c in cars)
        grid = np.arange(t0, t1, 0.5)
        P = np.vstack([np.interp(grid, data[c]["t"], data[c]["prog"]) for c in cars])
        leader = np.argmax(P, axis=0)
        for i, c in enumerate(cars):
            lead = leader == i
            frac = float(lead.mean())
            ev = data[c]["ev"]
            nl = nn = 0
            for e in ev:
                ts = data[c]["t0"] + e["race_time"]
                j = int(np.clip(np.searchsorted(grid, ts), 0, len(grid)-1))
                if lead[j]: nl += 1
                else: nn += 1
            walls = sum(1 for e in ev if e.get("kind") == "wall")
            print(f"{os.path.basename(run):<16} {c:<4} {100*frac:6.1f}% {len(ev):4d} "
                  f"{walls:4d} {nl:10d} {nn:10d}")
            agg.setdefault(run, []).append((frac, len(ev), nl, nn))
    print()
    for run, rows in agg.items():
        f = [r[0] for r in rows]
        print(f"{os.path.basename(run)}  先頭率 平均 {100*np.mean(f):.1f}% "
              f"（{100*min(f):.0f}-{100*max(f):.0f}%）  "
              f"罰 先頭時 {sum(r[2] for r in rows)} / 非先頭 {sum(r[3] for r in rows)}")


if __name__ == "__main__":
    main(sys.argv[1:])
