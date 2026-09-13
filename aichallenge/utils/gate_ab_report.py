#!/usr/bin/env python3
"""安全ゲート A/B の腕比較（bag 不要・autoware.log の 🏁ego 行 2 Hz だけ）。
シーン境界＝位置の跳び ≥ 8 m。シーンごとに 所要秒・v<0.78 秒・v<0.24 秒・|舵| p50（低速時）・スタック検知回数。
使い方: gate_ab_report.py output/gate_ab.manifest   （行: <arm> <dir> ...）"""
import re, sys, os, math, numpy as np
EGO = re.compile(r"\[(\d+\.\d+)\].*?🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=([-+\d.]+) v=([-+\d.]+) 指令 舵=([-+\d.]+)")
def scenes(log):
    rows = []
    for line in open(log, errors="ignore"):
        m = EGO.search(line)
        if m: rows.append(tuple(float(g) for g in m.groups()))
        elif "スタックを検知" in line: rows.append(("stuck",))
    out, cur, last = [], [], None
    for r in rows:
        if r[0] == "stuck":
            if cur: cur.append(r)
            continue
        if last is not None and math.hypot(r[1]-last[1], r[2]-last[2]) >= 8.0:
            out.append(cur); cur = []
        cur.append(r); last = r
    if cur: out.append(cur)
    res = []
    for sc in out:
        ego = [r for r in sc if r[0] != "stuck"]; st = sum(1 for r in sc if r[0] == "stuck")
        if len(ego) < 4: continue
        t = np.array([r[0] for r in ego]); v = np.abs(np.array([r[4] for r in ego])); d = np.abs(np.array([r[5] for r in ego]))
        dt = np.diff(t, append=t[-1] + 0.5)
        moving = t > t[0] + 8.0   # 発進待ちのグリッド静止を除く
        res.append(dict(dur=t[-1]-t[0], slow=float(dt[(v < 0.78) & moving].sum()), crawl=float(dt[(v < 0.24) & moving].sum()),
                        steer_slow=float(np.median(d[(v < 0.78) & moving])) if ((v < 0.78) & moving).any() else float("nan"), stuck=st))
    return res
man = sys.argv[1]; runs = []
for line in open(man):
    f = line.split()
    if len(f) >= 2 and os.path.isdir(f[1]): runs.append((f[0], f[1]))
    elif len(f) >= 2 and os.path.isdir("output/" + f[1]): runs.append((f[0], "output/" + f[1]))
for arm, d in runs:
    log = os.path.join(d, "d1", "autoware.log")
    if not os.path.exists(log): continue
    sc = scenes(log)
    print(f"== {arm:5s} {os.path.basename(d)}  シーン {len(sc)}")
    print("   scene  所要s  v<0.78 s  v<0.24 s  |舵|p50@低速  stuck")
    for i, s in enumerate(sc):
        print(f"   {i+1:>5d} {s['dur']:6.1f} {s['slow']:9.1f} {s['crawl']:9.1f} {s['steer_slow']:12.3f} {s['stuck']:6d}")
