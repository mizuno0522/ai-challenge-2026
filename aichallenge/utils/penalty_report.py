#!/usr/bin/env python3
"""ペナルティ秒を主指標として出す。**レースタイムのばらつきの84%はこれで説明できる。**

なぜ要るのか
------------
`d1-result-details.json` に `penalty_events`（kind / lap / race_time / duration）が
ずっと入っていたが、誰も集計していなかった。6周完走した32走行で測ると:

    ペナルティ秒 と 総秒 の相関 r = 0.915
    回帰 総秒 = 273 + 1.63 × 罰秒
    罰 0秒 の走行 = 257秒 / 罰 197秒 の走行 = 534秒

傾きが 1 を超えるのは、制限中の徐行に加えて**失った速度を 0.36-0.58m/s² で
取り戻す時間**が乗るため（[[stopping_costs_15_seconds]]）。

そして「追い越し区間で車が動かなくなる」の正体もこれだった。実車速が
**1.39m/s(=5.0km/h)ちょうど**で平坦に張り付くのは摩擦でも詰まりでもなく、
**壁に触れた罰としての速度制限**（[[overtake_segment_is_slow_in_both_arms]] の
「ほぼ動かない36-38%」の3割がこれで、残りも同種と見てよい）。

⚠️ [[wall_contact_pin_is_the_unmeasured_bucket]] は「毎レース24-29秒」と
   記録していたが、**実際は100-290秒**で5-10倍の過小評価だった。

使い方:
    python3 aichallenge/utils/penalty_report.py output/20260812-204643
    python3 aichallenge/utils/penalty_report.py 'output/2026081*' --where   # 場所とモード
    python3 aichallenge/utils/penalty_report.py --ab base out/A... vs mppi out/B...
"""
import argparse
import collections
import glob
import json
import os
import re
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def details_of(target):
    if target.endswith(".json"):
        return [target]
    return sorted(glob.glob(f"{target}/d1-result-details.json"))


def expand(targets):
    out = []
    for t in targets:
        hits = sorted(glob.glob(t)) if any(c in t for c in "*?[") else [t]
        for h in hits:
            out += details_of(h)
    return out


def load(paths):
    runs = []
    for p in paths:
        try:
            d = json.load(open(p))
        except Exception:                                   # noqa: BLE001
            continue
        if "penalty_events" not in d:
            continue
        d["_run"] = os.path.basename(os.path.dirname(p))
        d["_dir"] = os.path.dirname(p)
        runs.append(d)
    return runs


def summarize(runs, label="全体"):
    if not runs:
        print("  対象なし")
        return None
    print(f"\n===== {label}  ({len(runs)}走行)")
    print(f"  {'run':18s}{'周':>3}{'総秒':>7}{'罰秒':>7}{'罰件':>5}  内訳")
    for d in sorted(runs, key=lambda z: z["penalty_total_seconds"]):
        c, s = collections.Counter(), collections.Counter()
        for p in d["penalty_events"]:
            c[p["kind"]] += 1
            s[p["kind"]] += p["duration"]
        print(f"  {d['_run']:18s}{d.get('lap_count', 0):3d}"
              f"{d.get('total_lap_time', 0):7.0f}"
              f"{d['penalty_total_seconds']:7.1f}{d['penalty_count']:5d}  "
              + " ".join(f"{k}:{s[k]:.0f}s×{c[k]}" for k in sorted(c)))

    pen = [d["penalty_total_seconds"] for d in runs]
    print(f"  罰秒 中央 {statistics.median(pen):.1f}s  "
          f"（{min(pen):.0f}〜{max(pen):.0f}）")

    # 相関は 6周完走に限る（周回数が違うと総秒が比較できない）
    six = [d for d in runs if d.get("lap_count") == 6]
    if len(six) >= 5:
        x = [d["penalty_total_seconds"] for d in six]
        y = [d["total_lap_time"] for d in six]
        n = len(x)
        mx, my = sum(x) / n, sum(y) / n
        cov = sum((a - mx) * (b - my) for a, b in zip(x, y))
        sx = sum((a - mx) ** 2 for a in x) ** 0.5
        sy = sum((b - my) ** 2 for b in y) ** 0.5
        if sx > 0 and sy > 0:
            b = cov / sum((a - mx) ** 2 for a in x)
            print(f"  6周完走 {n}本: 罰秒×総秒 r={cov/(sx*sy):.3f}  "
                  f"総秒 = {my-b*mx:.0f} + {b:.2f}×罰秒")
    return dict(n=len(runs), med=statistics.median(pen),
                total=sum(pen), events=sum(d["penalty_count"] for d in runs))


def where(runs):
    """場所（弧長）と、そのとき BT が出していたモードで分類する。"""
    import numpy as np
    from encounter_report import Frenet
    from overtake_pin_report import parse_log
    fr = Frenet()
    hist, mode, lats = collections.Counter(), collections.Counter(), []
    n = 0
    for d in runs:
        lg = os.path.join(d["_dir"], "d1", "autoware.log")
        if not os.path.exists(lg):
            lg = os.path.join(d["_dir"], "autoware.log")
        if not os.path.exists(lg) or not d["penalty_events"]:
            continue
        L = open(lg, errors="ignore").read()
        m = re.search(r"\[(1[0-9]{9}\.[0-9]+)\][^\n]*Lap 1 completed", L)
        if not m or not d.get("laps"):
            continue
        race0 = float(m.group(1)) - d["laps"][0]
        rows = parse_log(lg)
        T = np.array([r[0] for r in rows]) if rows else None
        bags = sorted(glob.glob(f"{d['_dir']}/d1/rosbag2_autoware/*.mcap"))
        ego = None
        if bags:
            from encounter_report import load_bag
            ego, _ = load_bag(bags[0])
            ET = np.array([e[0] for e in ego]) if ego else None
        for p in d["penalty_events"]:
            if p["kind"] != "wall":
                continue
            t = race0 + p["race_time"]
            n += 1
            if T is not None and len(T):
                j = int(np.clip(np.searchsorted(T, t), 0, len(rows) - 1))
                if abs(rows[j][0] - t) <= 2.0:
                    mode[rows[j][1]] += p["duration"]
            if ego:
                k = int(np.clip(np.searchsorted(ET, t), 0, len(ego) - 1))
                s, off = fr.project(ego[k][1], ego[k][2])
                hist[int(s // 10) * 10] += p["duration"]
                lats.append(off)

    if not n:
        print("\n  壁ペナルティなし")
        return
    print(f"\n  --- 壁ペナルティ {n}件 の発生地点（s 10m刻み・合計秒）---")
    tot = sum(hist.values()) or 1.0
    top = max(hist.values()) if hist else 1.0
    for k, v in sorted(hist.items(), key=lambda kv: -kv[1])[:10]:
        print(f"    s={k:3d}-{k+10:3d}m {v:6.1f}s ({100*v/tot:4.1f}%) "
              + "#" * int(36 * v / top))
    if lats:
        print(f"    発生時の|線からの横位置| 中央 "
              f"{statistics.median([abs(x) for x in lats]):.2f}m")
    print(f"\n  --- そのとき BT が出していたモード（合計秒）---")
    mt = sum(mode.values()) or 1.0
    for k, v in mode.most_common():
        print(f"    {k:22s} {v:7.1f}s ({100*v/mt:4.1f}%)")
    lane = sum(v for k, v in mode.items() if "Lane" in k)
    esc = sum(v for k, v in mode.items() if "Escape" in k)
    ot = sum(v for k, v in mode.items()
             if "Overtake" in k or "オフセット" in k)
    print(f"    ＝ 通常のライン走行 {100*lane/mt:.0f}% / 脱出 {100*esc/mt:.0f}% / "
          f"横に出ている状態 {100*ot/mt:.0f}%")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("targets", nargs="+")
    ap.add_argument("--ab", action="store_true",
                    help="「名前 対象... vs 名前 対象...」の2群比較")
    ap.add_argument("--where", action="store_true",
                    help="場所と BT モードで分類する（bag が要るので遅い）")
    a = ap.parse_args()

    if not a.ab:
        runs = load(expand(a.targets))
        summarize(runs)
        if a.where:
            where(runs)
        return

    groups, cur = [], None
    for tok in a.targets:
        if tok in ("--", "vs"):
            cur = None
        elif cur is None:
            cur = [tok, []]
            groups.append(cur)
        else:
            cur[1].append(tok)
    if len(groups) != 2:
        ap.error("「名前 対象... vs 名前 対象...」の2群で指定すること（区切りは vs）")
    res = []
    for name, targets in groups:
        runs = load(expand(targets))
        res.append((name, summarize(runs, name)))
        if a.where:
            where(runs)
    (na, A), (nb, B) = res
    if A and B:
        print(f"\n===== {na} → {nb}")
        print(f"  罰秒 中央 {A['med']:6.1f} → {B['med']:6.1f} s")
        print(f"  罰件 合計 {A['events']:6d} → {B['events']:6d} 件")
        print("\n  ⚠️ 罰秒は総秒と r=0.915 で結びつく。まずこれを下げること。")


if __name__ == "__main__":
    main()
