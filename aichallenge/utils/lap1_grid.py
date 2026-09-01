#!/usr/bin/env python3
"""発進 1 周目の壁を「グリッド位置」と「相手との距離」で解剖する（P1 の計器・2026-09-01）。

    python3 aichallenge/utils/lap1_grid.py [manifest]

【なぜ要るか】4 台デュエル 18 レースで、lap1 の壁の生件数が **スロット別に 19/9/48/9** と
偏っていた（P3 が 56%）。これは版に依らない（T15 20・T12b 12・T3 12・T8 4 が全部 P3）。
P1 の仮説「グリッドから 4 台が同時に同じ線へ寄り、押し出されて壁に張り付く」を、
**同じレースの 4 台の bag を同じ壁時計で突き合わせて**試す。

【時計】各車の原点 = その車が初めて 0.5 m/s を超えた時刻（グリッド解放・[[wall_where3]] と同じ）。
罰の `race_time` をそれに足して壁時計へ直す。bag の `log_time` は同一ホストなので**車をまたいで比較できる**。

⚠️ 接触閾値は 0.85 m（[[wall_overlap_is_not_the_corridor]]）。占有格子の 0 は物理的な壁ではない。
⚠️ 相手との距離は**中心間**。真横の接触は中心間 ≈1.8 m で起きる（[[abeam_stall_is_contact_penalty]]）。
"""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
import wall_where as W
from corner_safety import _clearance as _clr

S, X, Y, PSI, K = course_map.load_line()
ROOT = "/home/mizuno/aichallenge-racingkart"
CONTACT = 0.85     # 壁の接触閾値
ABEAM = 1.85       # 相手と接触する中心間距離


def corners_clr(x, y, psi, k):
    cs, sn = np.cos(psi[k]), np.sin(psi[k])
    return min(float(_clr(np.array([x[k] + dx * cs - dy * sn]),
                          np.array([y[k] + dx * sn + dy * cs]))[0])
               for dx, dy in ((1.0, .65), (1.0, -.65), (-.6, .65), (-.6, -.65)))


def s_of(xk, yk):
    i = int(np.argmin((X - xk) ** 2 + (Y - yk) ** 2))
    return float(S[i]), i


def signed_lat(xk, yk, i):
    """参照線から見た横位置（左が正）。"""
    dx, dy = xk - X[i], yk - Y[i]
    return float(-np.sin(PSI[i]) * dx + np.cos(PSI[i]) * dy)


def track_cached(cardir):
    """bag の軌跡を npz にキャッシュして読む（mcap の復号が遅いため）。"""
    cache = os.path.join(cardir, "_track.npz")
    if os.path.exists(cache):
        z = np.load(cache)
        return z["t"], z["x"], z["y"], z["v"]
    tr = W.track(cardir)
    if tr is None:
        return None
    t, x, y, v = tr
    try:
        np.savez_compressed(cache, t=t, x=x, y=y, v=v)
    except OSError:
        pass
    return tr


def load_run(run):
    """1 レースの 4 台を読む。戻り値 {slot: (t, x, y, v, psi, t0)}。"""
    cars = {}
    for slot in (1, 2, 3, 4):
        tr = track_cached(os.path.join(run, f"d{slot}"))
        if tr is None:
            continue
        t, x, y, v = tr
        if not len(t) or not (v > 0.5).any():
            continue
        psi = np.arctan2(np.gradient(y), np.gradient(x))
        cars[slot] = (t, x, y, v, psi, float(t[int(np.argmax(v > 0.5))]))
    return cars


def rival_min(cars, me, wall_t, back=0.0):
    """壁時計 wall_t（back 秒前まで遡る）での、自車と他車の中心間距離の最小。"""
    t, x, y = cars[me][0], cars[me][1], cars[me][2]
    lo = np.searchsorted(t, wall_t - back)
    hi = np.searchsorted(t, wall_t) + 1
    lo, hi = max(0, min(lo, len(t) - 1)), max(1, min(hi, len(t)))
    best = np.inf
    for o, c in cars.items():
        if o == me:
            continue
        to, xo, yo = c[0], c[1], c[2]
        for k in range(lo, hi):
            j = int(np.searchsorted(to, t[k]))
            if j >= len(to):
                j = len(to) - 1
            if abs(to[j] - t[k]) > 0.5:
                continue
            d = float(np.hypot(x[k] - xo[j], y[k] - yo[j]))
            best = min(best, d)
    return best if np.isfinite(best) else None


def main(mf):
    runs, vers = [], {}
    for ln in open(mf):
        p = ln.rstrip("\n").split("\t")
        if len(p) < 6:
            continue
        runs.append(p[1])
        vers[p[1]] = {int(c.split("=")[0][1]): c.split("=")[1] for c in p[2:6]}

    recs = []
    used = 0
    for run in runs:
        d = os.path.join(ROOT, "output", run)
        cars = load_run(d)
        if len(cars) < 4:
            continue
        used += 1
        for slot in (1, 2, 3, 4):
            f = os.path.join(d, f"d{slot}-result-details.json")
            if not os.path.exists(f):
                continue
            ev = json.load(open(f)).get("penalty_events", [])
            t, x, y, v, psi, t0 = cars[slot]
            for e in ev:
                if e.get("kind") != "wall" or e.get("lap") != 1:
                    continue
                wt = t0 + e["race_time"]
                k = int(max(0, min(np.searchsorted(t, wt), len(t) - 1)))
                s0, i = s_of(x[k], y[k])
                recs.append(dict(
                    run=run, slot=slot, ver=vers[run][slot],
                    rt=e["race_time"], dur=e.get("duration", 0.0),
                    s=s0, lat=signed_lat(x[k], y[k], i),
                    clr=corners_clr(x, y, psi, k), v=float(v[k]),
                    rmin=rival_min(cars, slot, wt),
                    rmin3=rival_min(cars, slot, wt, back=3.0),
                ))

    if not recs:
        print(f"bag のある完了レースがまだ無い（manifest {len(runs)} 行・4 台そろった {used} 本）")
        return
    print(f"== 発進 1 周目の壁 {len(recs)} 件 / bag のそろった {used} レース  （manifest {mf}）")

    def blk(name, rows):
        if not rows:
            return
        a = lambda k: np.array([r[k] for r in rows], dtype=float)
        rm = np.array([r["rmin3"] for r in rows if r["rmin3"] is not None], dtype=float)
        print(f"\n{name}  件数 {len(rows)}  本あたり —")
        print(f"   発生 race_time  中央 {np.median(a('rt')):5.1f}s   最小 {a('rt').min():5.1f}s"
              f"   60秒以内 {int((a('rt') < 60).sum())}/{len(rows)}")
        print(f"   罰の秒         合計 {a('dur').sum():6.1f}s   中央 {np.median(a('dur')):.2f}s")
        print(f"   発生時の速度    中央 {np.median(a('v')):5.2f} m/s  v<1 {int((a('v') < 1).sum())}/{len(rows)}")
        print(f"   壁までの余裕    中央 {np.median(a('clr')):5.2f} m   <{CONTACT} {int((a('clr') < CONTACT).sum())}/{len(rows)}")
        print(f"   横位置(左が正)  中央 {np.median(a('lat')):+5.2f} m   左 {int((a('lat') > 0).sum())} / 右 {int((a('lat') <= 0).sum())}")
        if len(rm):
            print(f"   ★相手との中心間（3秒前まで） 中央 {np.median(rm):5.2f} m"
                  f"   <{ABEAM}m {int((rm < ABEAM).sum())}/{len(rm)}"
                  f"   <3m {int((rm < 3.0).sum())}/{len(rm)}")
        h = {}
        for r in rows:
            h[int(r["s"] // 30) * 30] = h.get(int(r["s"] // 30) * 30, 0) + 1
        top = sorted(h.items(), key=lambda kv: -kv[1])[:4]
        print("   場所 s(30m ビン)  " + "  ".join(f"{k}-{k+30}:{n}" for k, n in top))

    blk("【全体】", recs)
    for slot in (1, 2, 3, 4):
        blk(f"【グリッド P{slot}】", [r for r in recs if r["slot"] == slot])
    print("\n版別（スロットの偏りを打ち消して読むこと）")
    for v in sorted({r["ver"] for r in recs}):
        rr = [r for r in recs if r["ver"] == v]
        print(f"   {v:6} {len(rr):3d} 件  罰秒 {sum(r['dur'] for r in rr):6.1f}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else f"{ROOT}/output/duel4_t8vs15.manifest")
