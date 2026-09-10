"""楔ハーネス（`wedge_ab.sh`）の判定（2026-09-10・M2 用）。

★**シナリオで対にして比べる**のが要点。シナリオごとに楔の難易度が大きく違うので、
腕ごとの平均を比べると難易度の差に埋もれる。同じシナリオの A と B を対にすれば、
難易度は差し引かれて処置だけが残る（`wedge_ab.sh` はシナリオ内で ABBA を組んでいる）。

測るもの: 脱出の発火から **10 m 離れるまでの秒数**（変位ベース）。
⚠️ 隣接サンプルの位置差分/dt で速度を測るとジッタを速度と読んで 0.1-0.6 秒と出る（§102.16.1 で踏んだ）。

使い方: python3 wedge_ab_report.py output/wedge_ab.manifest
"""
import collections
import glob
import os
import re
import statistics as st
import sys

import numpy as np

EGO = re.compile(r"\[(\d{10}\.\d+)\].*🏁ego xy=\(([-\d.]+),([-\d.]+)\) yaw=([-+\d.]+) v=([-+\d.]+)")
ESC = re.compile(r"\[(\d{10}\.\d+)\].*Escape started \(dir=(\w+), streak=(\d+)\)(?:.*型=(\w+))?")


def trial(run):
    """1 試行のログから (脱出回数, 最初の脱出の型, 脱出秒, 10m 到達したか) を出す。"""
    logs = glob.glob(f"output/{run}/d*/autoware.log")
    if not logs:
        return None
    txt = open(logs[0], errors="ignore").read()
    ego = [(float(a), float(b), float(c), float(d), float(e)) for a, b, c, d, e in EGO.findall(txt)]
    esc = ESC.findall(txt)
    if not ego:
        return None
    et = np.array([z[0] for z in ego])
    n_esc = len(esc)
    kind, dur, reached = None, None, False
    firsts = [e for e in esc if int(e[2]) == 0]
    if firsts:
        t0 = float(firsts[0][0])
        kind = firsts[0][3] or None
        j = max(int(np.searchsorted(et, t0)) - 1, 0)
        x0, y0 = ego[j][1], ego[j][2]
        for (tt, x, y, _, _) in ego[j:]:
            if np.hypot(x - x0, y - y0) > 10.0:
                dur = tt - t0
                reached = True
                break
        if dur is None and ego:
            dur = ego[-1][0] - t0        # 打ち切り（10 m 届かず）
    return n_esc, kind, dur, reached


def main(man):
    rows = []
    for line in open(man):
        f = line.split()
        if len(f) < 3:
            continue
        arm, run, scen = f[0], f[1], f[2]
        r = trial(run)
        if r:
            rows.append((arm, scen, *r))
    print(f"試行 {len(rows)}（manifest {sum(1 for _ in open(man))} 行）")
    if not rows:
        return
    print(f"\n--- 脱出が起きた割合（＝ハーネスが楔を再現できているか・★陽性対照）")
    for a in sorted({r[0] for r in rows}):
        v = [r for r in rows if r[0] == a]
        fired = sum(1 for r in v if r[2] > 0)
        print(f"  腕 {a}: {fired}/{len(v)} = {fired/len(v):.0%} で脱出が発火"
              f" / 10 m 到達 {sum(1 for r in v if r[5])/len(v):.0%}")
    print(f"\n--- 発火した試行の型の内訳")
    for a in sorted({r[0] for r in rows}):
        c = collections.Counter(r[3] for r in rows if r[0] == a and r[3])
        print(f"  腕 {a}: {dict(c)}")

    for only in (None, "wall"):
        lab = "全型" if only is None else "★壁型のみ（M2 の対象）"
        by = collections.defaultdict(dict)
        for arm, scen, n, kind, dur, reached in rows:
            if dur is None or (only and kind != only):
                continue
            by[scen].setdefault(arm, []).append(dur)
        pairs = [(s, st.median(d["A"]), st.median(d["B"]))
                 for s, d in by.items() if "A" in d and "B" in d]
        print(f"\n--- {lab}: 対になったシナリオ {len(pairs)} 本")
        if len(pairs) < 3:
            print("   対が少なすぎる（判定不能）")
            continue
        dif = [b - a for _, a, b in pairs]
        A = [a for _, a, _ in pairs]
        B = [b for _, _, b in pairs]
        win = sum(1 for d in dif if d < 0)
        print(f"   A 中央 {st.median(A):.1f}s / B 中央 {st.median(B):.1f}s")
        print(f"   ★対の差(B−A) 中央 {st.median(dif):+.2f}s / 平均 {st.mean(dif):+.2f}s"
              f" / sd {st.stdev(dif):.2f}")
        print(f"   B が速かった対: {win}/{len(pairs)}（符号検定の目安: 偏りが無ければ半分）")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1])
