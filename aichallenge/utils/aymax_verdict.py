#!/usr/bin/env python3
"""`aymax_ab.sh` の manifest を、事前登録した線で読む（2026-08-27）。

    python3 aichallenge/utils/aymax_verdict.py output/aymax_ab_*.manifest

主指標は **清走ラップの中央値**（6周のうち1周目を除く5周の中央）。総秒を主にしない
のは、1件の楔で平均が動くため（08-23 の否決が n=2 でそれに負けた）。

⚠️ 適用値が期待と違う走行・30Hz 未満の走行は**除外して**集計する。除外は必ず表示する
（黙って落とすと「全部通った」に見える）。
"""
import json
import os
import sys

import numpy as np


def load(run):
    # eval は d1/ の下に書く（2台ハーネスは走行ディレクトリ直下）。両方見る。
    for p in (os.path.join("output", run, "d1", "result-summary.json"),
              os.path.join("output", run, "result-summary.json")):
        if os.path.isfile(p):
            break
    if not os.path.isfile(p):
        return None
    o = json.load(open(p))
    for v in o.get("vehicles", []):
        if v.get("vehicle_number") == 1:
            return v
    return None


def main(path):
    rows = []
    for ln in open(path):
        f = ln.rstrip("\n").split("\t")
        if len(f) < 5:
            continue
        lab, run = f[0], f[1]
        kv = dict(x.split("=", 1) for x in f[2:] if "=" in x)
        rows.append((lab, run, kv))

    expect = {"A": float(os.environ.get("VAL_A", 11.5)),
              "B": float(os.environ.get("VAL_B", 15.0))}

    print(f"{'腕':<3} {'走行':<16} {'適用':>6} {'Hz':>5} {'周':>3} "
          f"{'清走中央':>9} {'最速':>7} {'総秒':>8}  備考")
    kept = {"A": [], "B": []}
    for lab, run, kv in rows:
        v = load(run)
        note = []
        try:
            ap = float(kv.get("applied", "nan"))
        except ValueError:
            ap = float("nan")
        if not (abs(ap - expect[lab]) < 1e-6):
            note.append(f"⚠️適用値≠{expect[lab]}")
        try:
            hz = float(kv.get("hz", "nan"))
        except ValueError:
            hz = float("nan")
        if not (hz >= 30.0):
            note.append("⚠️30Hz未満")
        if v is None:
            print(f"{lab:<3} {run:<16} {kv.get('applied','?'):>6} "
                  f"{kv.get('hz','?'):>5} {'?':>3} {'-':>9} {'-':>7} {'-':>8}  ⚠️結果なし")
            continue
        laps = v.get("laps") or []
        clean = laps[1:]
        med = float(np.median(clean)) if clean else float("nan")
        print(f"{lab:<3} {run:<16} {kv.get('applied','?'):>6} {kv.get('hz','?'):>5} "
              f"{v.get('lap_count',0):>3} {med:9.2f} {v.get('min_lap_time',0):7.2f} "
              f"{v.get('total_lap_time',0):8.1f}  {' '.join(note)}")
        if not note and clean:
            kept[lab].append((med, clean, v.get("total_lap_time", float("nan"))))

    print()
    for lab in ("A", "B"):
        k = kept[lab]
        if not k:
            print(f"{lab}(ay_max={expect[lab]}): 使える走行が無い")
            continue
        meds = [x[0] for x in k]
        pooled = [t for x in k for t in x[1]]
        tot = [x[2] for x in k]
        print(f"{lab}(ay_max={expect[lab]}) n={len(k)}本  "
              f"清走中央の中央 {np.median(meds):6.2f}  各本 {['%.2f' % m for m in meds]}  "
              f"全清走ラップ n={len(pooled)} 中央 {np.median(pooled):6.2f} "
              f"sd {np.std(pooled, ddof=1):5.2f}  総秒中央 {np.median(tot):7.1f}")

    if kept["A"] and kept["B"]:
        d = np.median([x[0] for x in kept["B"]]) - np.median([x[0] for x in kept["A"]])
        print(f"\n差 B-A = {d:+.2f} 秒/周（負なら B が速い）")
        print("採用線: -0.50 秒以上 かつ 拒否条件なし。"
              + ("→ **ラップの線は満たす**" if d <= -0.50 else "→ ラップの線に届かない"))
        print("⚠️ 隅p10 / <0.15m は corner_safety.py で別に見ること（拒否条件）:")
        for lab in ("A", "B"):
            runs = " ".join("output/" + r for l, r, _ in rows if l == lab)
            print(f"    {lab}: python3 aichallenge/utils/corner_safety.py {runs}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "output/latest_aymax.manifest")
