#!/usr/bin/env python3
"""壁の罰が**どの s** で起きているかを出す（2026-08-27）。

    python3 aichallenge/utils/wall_where.py output/20260827-212533 [...]

【なぜ罰の race_time を使わないか】`penalty_events` の時刻はレース時計で、mcap の
時計と合わせる必要がある（実測ずれ 4.4 秒・[[lateral_separation_meter_must_be_body_frame]]）。
代わりに**罰そのものの署名**を使う: wall-recovery が入ると速度が **1.39 m/s(=5km/h)
に約 10 秒固定**される。その張り付きの**立ち上がり直前の位置**が接触点。
時計合わせが要らないぶん頑健。

⚠️ crash の罰も同じ速度固定を使うので、この方法は wall と crash を区別しない。
   件数比（今夜の4台: 壁 139 / 追突 12）から、拾えるものの大半は壁。
"""
import os
import sys

import numpy as np

sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

S, X, Y, PSI, K = course_map.load_line()
PIN = 1.39          # 罰の速度[m/s]
TOL = 0.08
MIN_SEC = 3.0       # これ以上続いたら罰とみなす


def load(bagdir):
    bag = None
    for root, _, files in os.walk(bagdir):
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
    if not t:
        return None
    return (np.array(t), np.array(x), np.array(y), np.array(v))


def onsets(t, v):
    """速度が PIN に張り付いた窓の**立ち上がり**の添字を返す。"""
    pin = np.abs(v - PIN) < TOL
    out, i, n = [], 0, len(pin)
    while i < n:
        if not pin[i]:
            i += 1; continue
        j = i
        while j < n and pin[j]:
            j += 1
        if t[j - 1] - t[i] >= MIN_SEC:
            out.append(i)
        i = j
    return out


def main(runs):
    alls = []
    for run in runs:
        for d in sorted(os.listdir(run)):
            if not d.startswith("d") or not os.path.isdir(os.path.join(run, d)):
                continue
            r = load(os.path.join(run, d))
            if r is None:
                continue
            t, x, y, v = r
            idx = onsets(t, v)
            if not idx:
                continue
            # 立ち上がりの 0.5 秒前（まだ罰が掛かる前）の位置で s を測る。
            for i in idx:
                k = max(0, i - 15)
                dd = (X - x[k]) ** 2 + (Y - y[k]) ** 2
                alls.append(float(S[int(np.argmin(dd))]))
            print(f"  {os.path.basename(run)}/{d}: {len(idx)}件")
    if not alls:
        print("罰の署名が見つからない"); return
    a = np.array(alls)
    print(f"\n計 {len(a)} 件")
    print("s の 20m ヒストグラム（* 1個 = 1件）")
    for lo in range(0, 360, 20):
        n = int(((a >= lo) & (a < lo + 20)).sum())
        bar = "*" * n
        mark = ""
        for b0, b1, name in ((70, 80, "線が壁に寄る"), (115, 125, "線が壁に寄る"),
                             (195, 205, "線が壁に寄る"), (58, 78, "通れない帯"),
                             (148, 167, "通れない帯"), (264, 293, "通れない帯")):
            if lo < b1 and lo + 20 > b0:
                mark = f"  ← {name} {b0}-{b1}"
                break
        print(f"  s{lo:3d}-{lo+20:3d} {n:3d} {bar}{mark}")


if __name__ == "__main__":
    main(sys.argv[1:])
