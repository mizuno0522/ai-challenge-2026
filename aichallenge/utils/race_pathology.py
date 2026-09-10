"""荒れたレースの「問題となる挙動」を洗い出す（09-11・利用者指示）。

【なぜ要るか】低速ゴーストで荒らしたら、綺麗なレースでは一度も出なかった
**420 秒超（決勝の打ち切り）が 1/4 の台で出た**。総秒だけでは「どこで何が起きたか」が分からない。
失われた時間を**帰属**させ、疑わしい挙動に名前を付けて数える。

【疑う挙動（先に列挙してから測る）】
  A 停止の長さ      … 10 秒以上動かない区間（罰の有無に関わらず）
  B 脱出の連鎖      … 同一エピソードで streak>=3（1 回で出られていない）
  C 同じ場所の再発  … 15 m 以内で 3 回以上の脱出（リミットサイクル）
  D 後退中の接近    … 後退中に他車が 3 m 以内（09-03 のルール変更で CRASH 対象）
  E 逆走・大回頭    … 参照線の向きと 120 度以上ずれた状態が 3 秒以上
  F 全開で動かない  … 加速指令 > 1.0 かつ |v| < 0.2 が 3 秒以上（race197 型）
  G 制御周期の割れ  … Ave Hz < 29.5
  H 罰の帰属        … wall / crash それぞれの秒と発生位置

⚠️ 「件数」は連鎖で膨らむ（楔 1 回が 12 件に見えた実例がある）ので、
   **事象（エピソード）**と**秒**を分けて出す。

使い方: python3 race_pathology.py output/duel4_crawl.manifest [--arms m2,base]
"""
import argparse
import collections
import glob
import json
import os
import re
import statistics as st

import numpy as np

EGO = re.compile(r"\[(\d{10}\.\d+)\].*🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=([-+\d.]+) v=([-+\d.]+) "
                 r"指令 舵=([-+\d.]+) 加速=([-+\d.]+)")
ESC = re.compile(r"\[(\d{10}\.\d+)\].*Escape started \(dir=(\w+), streak=(\d+)\)(?:.*型=(\w+))?")
HZ = re.compile(r"Ave: ([\d.]+) Hz")

ENV = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
_line = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1)
_LX, _LY, _PSI = _line[:, 1], _line[:, 2], _line[:, 3]


def nearest_psi(x, y):
    i = int(np.argmin((_LX - x) ** 2 + (_LY - y) ** 2))
    return _PSI[i]


def analyse(run, car):
    log = f"output/{run}/{car}/autoware.log"
    det = f"output/{run}/{car}-result-details.json"
    if not os.path.exists(log):
        return None
    txt = open(log, errors="ignore").read()
    e = [(float(a), float(b), float(c), float(d), float(f), float(g), float(h))
         for a, b, c, d, f, g, h in EGO.findall(txt)]
    if len(e) < 20:
        return None
    t = np.array([z[0] for z in e]); x = np.array([z[1] for z in e]); y = np.array([z[2] for z in e])
    yaw = np.array([z[3] for z in e]); v = np.array([z[4] for z in e]); acc = np.array([z[6] for z in e])
    # ★発進前を除く（09-11）。グリッドで青信号を待つ間、車は**静止したまま加速指令 +2.0** を
    # 出し続けるので、そのまま数えると全台が「停止 30 秒・全開空転 30 秒」になる（実測）。
    # 今朝 G の欠陥（発火の 97.7% が発進前）で踏んだのと同じ罠。発進＝初めて v>0.5 になった時刻。
    mv = np.where(np.abs(v) > 0.5)[0]
    if len(mv) == 0:
        return None
    k0 = int(mv[0])
    t, x, y, yaw, v, acc = t[k0:], x[k0:], y[k0:], yaw[k0:], v[k0:], acc[k0:]
    if len(t) < 20:
        return None
    t_go = t[0]
    dt = np.diff(t, prepend=t[0])
    out = {"n": len(t)}

    def runs_of(mask, min_sec):
        """連続して True の区間で min_sec 以上のものを (開始, 長さ) で返す。"""
        res = []; i = 0
        while i < len(mask):
            if not mask[i]: i += 1; continue
            j = i
            while j + 1 < len(mask) and mask[j + 1]: j += 1
            if t[j] - t[i] >= min_sec: res.append((t[i], t[j] - t[i], i))
            i = j + 1
        return res

    stops = runs_of(np.abs(v) < 0.2, 10.0)
    out["A_停止10s以上_回"] = len(stops)
    out["A_停止秒"] = round(sum(s[1] for s in stops), 1)

    esc = [z for z in ESC.findall(txt) if float(z[0]) >= t_go]   # ★発進後だけ
    out["脱出_全"] = len(esc)
    out["脱出_初回"] = sum(1 for z in esc if int(z[2]) == 0)
    out["B_連鎖3以上_回"] = sum(1 for z in esc if int(z[2]) >= 3)
    kinds = collections.Counter(z[3] for z in esc if int(z[2]) == 0 and z[3])
    out["型"] = dict(kinds)

    # C 同じ場所の再発
    pts = []
    et = np.array([float(z[0]) for z in esc]) if esc else np.array([])
    for tt in et:
        j = int(np.searchsorted(t, tt)) - 1
        if 0 <= j < len(x): pts.append((x[j], y[j]))
    cyc = 0
    if pts:
        used = [False] * len(pts)
        for i in range(len(pts)):
            if used[i]: continue
            grp = [k for k in range(len(pts)) if not used[k]
                   and np.hypot(pts[k][0] - pts[i][0], pts[k][1] - pts[i][1]) < 15.0]
            if len(grp) >= 3: cyc += 1
            for k in grp: used[k] = True
    out["C_同一地点3回以上"] = cyc

    # E 逆走・大回頭
    ref = np.array([nearest_psi(xx, yy) for xx, yy in zip(x[::5], y[::5])])
    d = np.abs(np.arctan2(np.sin(yaw[::5] - ref), np.cos(yaw[::5] - ref)))
    tt5 = t[::5]
    m = d > np.radians(120)
    rev = 0.0; i = 0
    while i < len(m):
        if not m[i]: i += 1; continue
        j = i
        while j + 1 < len(m) and m[j + 1]: j += 1
        if tt5[j] - tt5[i] >= 3.0: rev += tt5[j] - tt5[i]
        i = j + 1
    out["E_逆向き秒"] = round(rev, 1)

    # F 全開で動かない
    spin = runs_of((acc > 1.0) & (np.abs(v) < 0.2), 3.0)
    out["F_全開空転_回"] = len(spin)
    out["F_全開空転秒"] = round(sum(s[1] for s in spin), 1)

    hz = [float(h) for h in HZ.findall(txt)]
    out["G_最小Hz"] = round(min(hz), 1) if hz else None

    out["低速秒_v<2"] = round(float(np.sum(dt[np.abs(v) < 2.0])), 1)
    if os.path.exists(det):
        d = json.load(open(det))
        out["完走"] = bool(d.get("finished")); out["総秒"] = d.get("total_lap_time")
        out["罰回数"] = d.get("penalty_count"); out["罰秒"] = d.get("penalty_total_seconds")
        for k, vv in (d.get("penalty_by_kind") or {}).items():
            out[f"H_{k}"] = vv.get("count", 0)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("manifest")
    ap.add_argument("--arms", default="")
    a = ap.parse_args()
    keep = set(x for x in a.arms.split(",") if x)
    rows = collections.defaultdict(list)
    for line in open(a.manifest):
        f = line.split("\t")
        if len(f) < 6: continue
        run = f[1].strip()
        for c in f[2:6]:
            c = c.strip()
            if "=" not in c: continue
            car, arm = c.split("=")
            if keep and arm not in keep: continue
            r = analyse(run, car)
            if r: rows[arm].append((run, car, r))
    keys = ["A_停止10s以上_回","A_停止秒","脱出_初回","B_連鎖3以上_回","C_同一地点3回以上",
            "E_逆向き秒","F_全開空転_回","F_全開空転秒","低速秒_v<2","罰回数","罰秒","総秒"]
    print(f"{'腕':7s} {'台':>3s} " + " ".join(f"{k[:11]:>12s}" for k in keys))
    for arm in sorted(rows):
        v = [r for _, _, r in rows[arm]]
        cells = []
        for k in keys:
            xs = [z[k] for z in v if z.get(k) is not None]
            cells.append(f"{st.median(xs):12.1f}" if xs else f"{'-':>12s}")
        print(f"{arm:7s} {len(v):3d} " + " ".join(cells))
    print("\n（各セルは中央値。件数は連鎖で膨らむので事象と秒を分けて見る）")
    print("\n=== 型の内訳（エピソード初回）")
    for arm in sorted(rows):
        c = collections.Counter()
        for _, _, r in rows[arm]: c.update(r.get("型", {}))
        print(f"  {arm:7s} {dict(c)}")
    print("\n=== ★問題の重い台（総秒が大きい順に 8 台）")
    allr = [(r["総秒"] or 0, arm, run, car, r) for arm in rows for run, car, r in rows[arm]]
    for tot, arm, run, car, r in sorted(allr, reverse=True)[:8]:
        print(f"  {tot:6.1f}s {arm:7s} {run}/{car}  停止{r['A_停止秒']:6.1f}s "
              f"空転{r['F_全開空転秒']:5.1f}s 逆向き{r['E_逆向き秒']:5.1f}s "
              f"脱出{r['脱出_初回']:2d}(連鎖{r['B_連鎖3以上_回']}) 罰{r.get('罰回数')}"
              f" 完走{'○' if r.get('完走') else '×'}")


if __name__ == "__main__":
    main()
