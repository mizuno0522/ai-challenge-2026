#!/usr/bin/env python3
"""3台/4台 soak を **全車プール**で読む（2026-08-27）。

    python3 aichallenge/utils/soak_verdict.py output/soak_4car.manifest

【なぜ全車をプールするか】ローカルの `make qualify` は **全車が同じコードのクローン**
（クラウドは d2/d3 が他チーム）。したがって

  - **順位と総秒は情報ゼロ**。同一の4台でも総秒が 338-405 と 66秒ばらけた
    （20260827-212533）。取り分 1.4秒/レースはこの雑音では見えない。
  - 逆に **1レースで標本が台数ぶん取れる**。壊れ方（罰・周回・完走）は全車から読む。

⚠️ 30Hz 未満の走行は CPU 飽和なので除外し、除外したことを必ず表示する。
"""
import glob
import json
import re
import os
import sys

import numpy as np


def stall_frac(run, n):
    """ソルバが回っていなかった時間の割合。

    `[mppi] Ave:` 行は **6.7 秒おき**に出る（solve のスロットル）。脱出枝は
    早期 return で帳簿を止めるので、**10 秒を超える行間隔＝止まっていた時間**。
    ⚠️ `Ave` の Hz 自体は「解いているときの速さ」しか言わない（脱出中は数えない）
    ので、周期が 30Hz でも車は止まっていられる（[[mppi_rate_metric_excludes_escape]]）。
    """
    f = os.path.join("output", run, f"d{n}", "autoware.log")
    if not os.path.isfile(f):
        return float("nan")
    ts = []
    for ln in open(f, errors="ignore"):
        if "Ave:" in ln:
            m = re.search(r"\[(1[0-9]{9}\.[0-9]+)\]", ln)
            if m:
                ts.append(float(m.group(1)))
    if len(ts) < 3:
        return float("nan")
    g = np.diff(np.array(ts))
    span = ts[-1] - ts[0]
    return float(g[g > 10.0].sum() / span) if span > 0 else float("nan")


def cars(run):
    out = []
    for p in sorted(glob.glob(os.path.join("output", run, "d*-result-details.json"))):
        try:
            out.append(json.load(open(p)))
        except (OSError, ValueError):
            pass
    return out


def main(path):
    arms = {}
    print(f"{'腕':<5} {'走行':<16} {'Hz':>5}  車ごとの [罰 / 周 / 総秒]")
    for ln in open(path):
        f = ln.rstrip("\n").split("\t")
        if len(f) < 4:
            continue
        lab, run = f[0], f[1]
        kv = dict(x.split("=", 1) for x in f[2:] if "=" in x)
        try:
            hz = float(kv.get("hz", "nan"))
        except ValueError:
            hz = float("nan")
        cs = cars(run)
        desc = "  ".join(f"[{c.get('penalty_count','?')}/{c.get('lap_count',0)}/"
                         f"{c.get('total_lap_time',0):.0f}]" for c in cs)
        note = "" if hz >= 30.0 else "  ⚠️30Hz未満→除外"
        print(f"{lab:<5} {run:<16} {kv.get('hz','?'):>5}  {desc}{note}")
        if hz >= 30.0 and cs:
            a = arms.setdefault(lab, {"pen": [], "lap": [], "fin": [], "tot": []})
            for c in cs:
                a["pen"].append(c.get("penalty_count", 0))
                a["lap"].append(c.get("lap_count", 0))
                a["tot"].append(c.get("total_lap_time", float("nan")))
                a["fin"].append(1 if c.get("lap_count", 0) >= 6 else 0)
                a.setdefault("stall", []).append(
                    stall_frac(run, c.get("vehicle_number", 0)))

    print()
    for lab, a in arms.items():
        n = len(a["pen"])
        print(f"{lab:<5} 車 n={n}  罰 中央 {np.median(a['pen']):.1f} 平均 {np.mean(a['pen']):.2f} "
              f"（{min(a['pen'])}-{max(a['pen'])}）  6周到達 {sum(a['fin'])}/{n}  "
              f"総秒 中央 {np.median(a['tot']):.1f}（{min(a['tot']):.0f}-{max(a['tot']):.0f}）")
        st = [x for x in a.get("stall", []) if x == x]
        if st:
            print(f"      止まり（ソルバ停止）  プール {100*np.mean(st):.1f}%  "
                  f"車ごと {['%.0f%%' % (100*x) for x in st]}")
    if len(arms) == 2:
        (la, aa), (lb, ab) = list(arms.items())
        print(f"\n罰の差 {lb}-{la} = {np.mean(ab['pen']) - np.mean(aa['pen']):+.2f} 件/車")
        print("⚠️ 総秒の差は読まないこと（同一コード4台で 66秒ばらける）。"
              "見るのは**罰・完走・制御周期**。")


if __name__ == "__main__":
    main(sys.argv[1])
