#!/usr/bin/env python3
"""発進 0-15 秒の壁は**どこ**で起きているか（C1c・2026-09-03）。

    python3 aichallenge/utils/wall_where_start.py <manifest> [...]

【なぜ要るか】§30.6 で「押し出しを物理的に消しても 0-15 秒の壁は減らない」＝主因は交通でなく
幾何、と分かった。**その幾何がどこか**を決めるのがこの計器。仮説は「左列が s=30-60 で
左壁（線から約 +2.2 m）に寄る」。当たっていれば処置は**線の右寄せ**（文献の定石＝幅制約つき raceline）。

出すもの（壁 1 件ごと）:
    s / 参照線からの横位置（左が正）/ どちらの壁か（左右どちらの余裕が小さいか）/
    4 隅の最小クリアランス / 速度 / 発生時刻 / グリッド列（左列=d1,d3／右列=d2,d4）

⚠️ 位置は `_track.npz`（bag の kinematic_state）から取る。時刻の原点は「初めて 0.5 m/s を
   超えた時刻」＝グリッド解放（[[wall_where3]] と同じ）。
⚠️ 占有格子はレース走路のもの。ピットは壁扱い（§29.1）だがこの帯は走路内なので使える。
"""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
from corner_safety import _clearance as _clr

ROOT = "/home/mizuno/aichallenge-racingkart"
S, X, Y, PSI, K = course_map.load_line()
CORNERS = ((1.0, 0.65), (1.0, -0.65), (-0.6, 0.65), (-0.6, -0.65))
LEFT_COL = (1, 3)     # 参照線上に並ぶ列（§28.1）
WINDOW = 15.0         # 「発進直後」の窓 [s]


def side_room(x, y, psi, side, probe=np.arange(0.1, 4.01, 0.1)):
    """その地点から `side`（+1=左）へ何 m 空いているか。"""
    for d in probe:
        px = x - np.sin(psi) * (side * d)
        py = y + np.cos(psi) * (side * d)
        if float(_clr(np.array([px]), np.array([py]))[0]) < 0.05:
            return float(d)
    return float(probe[-1])


def corners_clr(x, y, psi):
    cs, sn = np.cos(psi), np.sin(psi)
    return min(float(_clr(np.array([x + dx * cs - dy * sn]),
                          np.array([y + dx * sn + dy * cs]))[0])
               for dx, dy in CORNERS)


def main(mfs):
    recs = []
    used = 0
    for mf in mfs:
        for ln in open(mf):
            p = ln.rstrip("\n").split("\t")
            if len(p) < 6:
                continue
            run = p[1]
            hz = [float(v) for v in p[6].replace("hz=", "").split() if v not in ("?", "")]
            if hz and min(hz) < 29.0:
                continue
            slots = {int(c.split("=")[0][1]): c.split("=")[1] for c in p[2:6]}
            used += 1
            for slot in (1, 2, 3, 4):
                d = os.path.join(ROOT, "output", run, f"d{slot}")
                jf = os.path.join(ROOT, "output", run, f"d{slot}-result-details.json")
                npz = os.path.join(d, "_track.npz")
                if not (os.path.exists(jf) and os.path.exists(npz)):
                    continue
                z = np.load(npz)
                t, x, y, v = z["t"], z["x"], z["y"], z["v"]
                if not len(t) or not (v > 0.5).any():
                    continue
                t0 = float(t[int(np.argmax(v > 0.5))])
                psi_all = np.arctan2(np.gradient(y), np.gradient(x))
                for e in json.load(open(jf)).get("penalty_events", []):
                    if e.get("kind") != "wall" or e.get("lap") != 1:
                        continue
                    rt = e["race_time"]
                    if rt > WINDOW:
                        continue
                    k = int(max(0, min(np.searchsorted(t, t0 + rt), len(t) - 1)))
                    i = int(np.argmin((X - x[k]) ** 2 + (Y - y[k]) ** 2))
                    lat = float(-np.sin(PSI[i]) * (x[k] - X[i]) + np.cos(PSI[i]) * (y[k] - Y[i]))
                    lr = side_room(x[k], y[k], PSI[i], +1.0)
                    rr = side_room(x[k], y[k], PSI[i], -1.0)
                    recs.append(dict(run=run, slot=slot, arm=slots[slot], rt=rt,
                                     s=float(S[i]), lat=lat, left=lr, right=rr,
                                     clr=corners_clr(x[k], y[k], psi_all[k]), v=float(v[k]),
                                     dur=e.get("duration", 0.0)))
    if not recs:
        print("該当なし"); return
    a = lambda k: np.array([r[k] for r in recs], dtype=float)
    print(f"== 発進 {WINDOW:.0f} 秒以内の lap1 壁 {len(recs)} 件 / {used} レース\n")
    print(f"  発生時刻   中央 {np.median(a('rt')):5.1f}s   罰秒 合計 {a('dur').sum():.1f}s")
    print(f"  速度       中央 {np.median(a('v')):5.2f} m/s")
    print(f"  4 隅の余裕 中央 {np.median(a('clr')):5.2f} m   <0.85 {int((a('clr')<0.85).sum())}/{len(recs)}")
    print(f"  横位置     中央 {np.median(a('lat')):+5.2f} m（左が正）"
          f"   左 {int((a('lat')>0).sum())} / 右 {int((a('lat')<=0).sum())}")
    nearL = int((a('left') < a('right')).sum())
    print(f"  ★近い壁   **左 {nearL} / 右 {len(recs)-nearL}**"
          f"   左の余裕 中央 {np.median(a('left')):.2f} m / 右 {np.median(a('right')):.2f} m")
    print("\n  s の分布（10 m ビン）")
    h = {}
    for r in recs:
        h[int(r["s"] // 10) * 10] = h.get(int(r["s"] // 10) * 10, 0) + 1
    for k in sorted(h):
        print(f"    s{k:3d}-{k+10:3d}  {h[k]:3d} {'#'*h[k]}")
    print("\n  グリッド列別（左列=d1,d3 は参照線上・右列=d2,d4 は線から −3.5 m）")
    for lab, ss in (("左列", LEFT_COL), ("右列", (2, 4))):
        r = [x for x in recs if x["slot"] in ss]
        if r:
            aa = lambda k: np.array([q[k] for q in r], dtype=float)
            nl = int((aa('left') < aa('right')).sum())
            print(f"    {lab}: {len(r):3d} 件  横位置中央 {np.median(aa('lat')):+5.2f}"
                  f"  近い壁 左{nl}/右{len(r)-nl}  s 中央 {np.median(aa('s')):5.1f}")
    print("\n  腕別（処置の有無で場所が変わるか）")
    for arm in sorted({r["arm"].rstrip("2") for r in recs}):
        r = [x for x in recs if x["arm"].rstrip("2") == arm]
        aa = lambda k: np.array([q[k] for q in r], dtype=float)
        print(f"    {arm:6}: {len(r):3d} 件  s 中央 {np.median(aa('s')):5.1f}"
              f"  横位置 {np.median(aa('lat')):+5.2f}  余裕 {np.median(aa('clr')):.2f}")


if __name__ == "__main__":
    main(sys.argv[1:] or [f"{ROOT}/output/duel4_p1_stage2.manifest"])
