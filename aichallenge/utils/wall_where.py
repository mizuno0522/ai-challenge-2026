#!/usr/bin/env python3
"""壁の罰が**どの s** で起きているかを出す（2026-08-28 版）。

    python3 aichallenge/utils/wall_where.py output/RUN [output/RUN ...]
    ARMS='new:RUN1,RUN2 base:RUN3,RUN4' python3 aichallenge/utils/wall_where.py

【なぜ罰の race_time を使わないか】`penalty_events` の時刻はレース時計で、mcap の
時計と合わせる必要がある（実測ずれ 4.4 秒）。代わりに**罰の署名**を使う:
wall-recovery が入ると速度が **1.39 m/s(=5km/h)** に固定される。その張り付きの
**立ち上がり直前の位置**が接触点。時計合わせが要らない。

★**検出器の陽性対照**（2026-08-28 追加）: 検出数と `penalty_events` の件数を必ず
並べて出す。今夜の初版は 12 件のうち 5 件しか拾えていなかったのに、それに気づく
仕組みが無かった。**取りこぼし率を表示しないこの種の解析は信用しない。**

⚠️ crash も同じ速度固定を使うので wall と crash を区別しない。件数比で判断すること
   （4台12車の実測: 壁 139 / 追突 12）。
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

S, X, Y, PSI, K = course_map.load_line()
PIN, TOL, MIN_SEC = 1.39, 0.15, 2.0

BANDS = ((58, 78, "通れない帯"), (70, 80, "線が壁に寄る"), (115, 125, "線が壁に寄る"),
         (148, 167, "通れない帯"), (195, 205, "線が壁に寄る"), (264, 293, "通れない帯"))


def track(cardir):
    bag = None
    for root, _, files in os.walk(cardir):
        for f in files:
            if f.endswith(".mcap"):
                bag = os.path.join(root, f)
    if bag is None:
        return None
    t, x, y, v = [], [], [], []
    with open(bag, "rb") as fh:
        r = make_reader(fh, decoder_factories=[DecoderFactory()])
        for _, _, raw, msg in r.iter_decoded_messages(
                topics=["/localization/kinematic_state"]):
            p = msg.pose.pose.position
            t.append(raw.log_time / 1e9); x.append(p.x); y.append(p.y)
            v.append(msg.twist.twist.linear.x)
    return (np.array(t), np.array(x), np.array(y), np.array(v)) if t else None


def onsets(t, v, gap_sec=0.6):
    """罰速度に張り付いた窓の立ち上がりを返す。

    ⚠️ **連続性を厳密に要求すると、クラウドでは1件も拾えない**（2026-08-28 実測:
    ローカルでは動くのにクラウドで検出0）。実車は罰速度の**周りで揺れる**ので、
    ±TOL を一瞬外れる。`gap_sec` 以内の途切れは同じ窓として繋ぐ。
    """
    pin = np.abs(v - PIN) < TOL
    idx = np.flatnonzero(pin)
    if not len(idx):
        return []
    segs, st, prev = [], idx[0], idx[0]
    for i in idx[1:]:
        if t[i] - t[prev] > gap_sec:       # 途切れが長い＝別の窓
            segs.append((st, prev)); st = i
        prev = i
    segs.append((st, prev))
    return [a for a, b in segs if t[b] - t[a] >= MIN_SEC]


def sfor(X_, Y_, x0, y0):
    return float(S[int(np.argmin((X_ - x0) ** 2 + (Y_ - y0) ** 2))])


def collect(runs):
    ss, det, rec = [], 0, 0
    for run in runs:
        for p in sorted(glob.glob(os.path.join(run, "d*-result-details.json"))
                        + glob.glob(os.path.join(run, "d*", "d*-result-details.json"))):
            car = os.path.basename(p).split("-")[0]
            try:
                rec += len(json.load(open(p)).get("penalty_events", []))
            except (OSError, ValueError):
                pass
            r = track(os.path.join(run, car))
            if r is None:
                continue
            t, x, y, v = r
            idx = onsets(t, v)
            det += len(idx)
            for i in idx:
                k = max(0, i - 15)          # 罰が掛かる 0.5 秒前
                ss.append(sfor(X, Y, x[k], y[k]))
    return np.array(ss), det, rec


def report(lab, ss, det, rec):
    cov = f"{100*det/rec:.0f}%" if rec else "—"
    print(f"\n### {lab}   検出 {det} / 罰の記録 {rec}（被覆 {cov}）")
    if rec and det < 0.7 * rec:
        print("  ⚠️ 取りこぼしが3割超。s の分布は偏っている可能性がある")
    if not len(ss):
        print("  該当なし"); return
    for lo in range(0, 350, 10):
        n = int(((ss >= lo) & (ss < lo + 10)).sum())
        if n == 0:
            continue
        mark = next((f"  ← {nm} {a}-{b}" for a, b, nm in BANDS if lo < b and lo + 10 > a), "")
        print(f"  s{lo:3d}-{lo+10:3d} {n:3d} {'*'*min(n,40)}{mark}")
    inb = sum(1 for s0 in ss if any(a <= s0 < b for a, b, _ in BANDS))
    print(f"  既知の帯に入る割合 {100*inb/len(ss):.0f}%（{inb}/{len(ss)}）")


def main(argv):
    arms = os.environ.get("ARMS", "")
    if arms:
        for part in arms.split():
            lab, runs = part.split(":", 1)
            # ⚠️ 素の走行名だけ output/ を前置する。絶対パスに前置して
            #    "output//tmp/..." を作り、検出0 を「壁が無い」と誤読しかけた。
            rs = [r if ("/" in r) else "output/" + r for r in runs.split(",")]
            report(lab, *collect(rs))
    else:
        report("全体", *collect(argv))


if __name__ == "__main__":
    main(sys.argv[1:])
