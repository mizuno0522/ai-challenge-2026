#!/usr/bin/env python3
"""ヘアピン s=218-230 の速度中央値（事前登録の副主指標・2026-08-27）。

eval は 1台なので「清走」の条件は不要（相手が居ない）。4m 刻みで出す。
"""
import sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
sys.path.insert(0, "/home/mizuno/aichallenge-racingkart/aichallenge/utils")
import course_map
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

S, X, Y, PSI, K = course_map.load_line()


def project(x, y):
    d = (X[None, :] - x[:, None]) ** 2 + (Y[None, :] - y[:, None]) ** 2
    return S[np.argmin(d, axis=1)]


def run(path):
    bag = None
    for root, _, files in os.walk(path):
        for f in files:
            if f.endswith(".mcap"):
                bag = os.path.join(root, f)
    if bag is None:
        return None
    xs, ys, vs = [], [], []
    with open(bag, "rb") as fh:
        r = make_reader(fh, decoder_factories=[DecoderFactory()])
        for _, ch, _, msg in r.iter_decoded_messages(
                topics=["/localization/kinematic_state"]):
            p = msg.pose.pose.position
            xs.append(p.x); ys.append(p.y)
            vs.append(msg.twist.twist.linear.x)
    if not xs:
        return None
    s = project(np.array(xs), np.array(ys))
    v = np.array(vs)
    out = []
    for lo in (218, 222, 226, 230):
        m = (s >= lo) & (s < lo + 4) & (v > 2.0)
        out.append((lo, int(m.sum()), float(np.median(v[m])) if m.sum() else float("nan")))
    m = (s >= 218) & (s < 234) & (v > 2.0)
    return out, float(np.median(v[m])) if m.sum() else float("nan")


for lab, runs in (("A(11.5)", sys.argv[1].split(",")), ("B(15.0)", sys.argv[2].split(","))):
    alls = []
    print(f"\n### {lab}")
    for rn in runs:
        res = run(f"output/{rn}")
        if res is None:
            print(f"  {rn}  mcap なし"); continue
        slices, tot = res
        alls.append(tot)
        print("  " + rn + "  " + "  ".join(f"s{lo}-{lo+4} n={n} v={v:.2f}" for lo, n, v in slices)
              + f"   | 218-234 中央 {tot:.2f}")
    if alls:
        print(f"  → 腕の中央 {np.median(alls):.2f} m/s")
