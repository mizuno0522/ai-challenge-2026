#!/usr/bin/env python3
"""**lead 有りで v<1 の連続最大秒**。「寄せずに線上で待つ」処置の副作用を見る。

なぜ（2026-08-24・ピアの指定）
`lane_pick` は両側が塞がれていると `side=0`＝寄せずに ACC で待つ。これは
「寄せた先に相手が居る」より安全だが、**停止車の後ろで待ち続ける**という
既知の失敗（132秒）に化ける可能性がある。だから「前に誰か居る状態で止まっている
連続時間」を副作用の主指標にする。⚠️ 処置腕が BASE を超えたら不採用。

使い方: python3 wait_behind.py <manifest>
"""
import json, math, sys, statistics as st
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

LOOK, HALF = 20.0, 1.6


def one(run, p=1):
    d = f"output/{run}/d{p}"
    bag = f"{d}/rosbag2_autoware/rosbag2_autoware_0.mcap"
    T, V, X, Y, PSI, RT, RP = [], [], [], [], [], [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = {}
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            if sch.name not in dec:
                dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
            o = dec[sch.name](m.data); t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                q = o.pose.pose.orientation
                T.append(t); V.append(o.twist.twist.linear.x)
                X.append(o.pose.pose.position.x); Y.append(o.pose.pose.position.y)
                PSI.append(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)))
            else:
                RT.append(t); RP.append([(v.position.x, v.position.y) for v in o.vehicles])
    T = np.array(T); V = np.array(V); RTa = np.array(RT)
    dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
    cur = mx = 0.0
    tot = 0.0
    for k in range(len(T)):
        j = int(np.argmin(np.abs(RTa - T[k]))) if len(RTa) else -1
        lead = False
        if j >= 0 and abs(RTa[j] - T[k]) <= 0.5:
            c, s = math.cos(PSI[k]), math.sin(PSI[k])
            for ox, oy in RP[j]:
                dx, dy = ox - X[k], oy - Y[k]
                if 0.0 < c*dx + s*dy <= LOOK and abs(-s*dx + c*dy) <= HALF:
                    lead = True
                    break
        if lead and V[k] < 1.0:
            cur += float(dt[k]); tot += float(dt[k]); mx = max(mx, cur)
        else:
            cur = 0.0
    return tot, mx


rows = []
for line in open(sys.argv[1]):
    f = line.rstrip("\n").split("\t")
    tot, mx = one(f[0])
    rows.append((f[1], tot, mx))
    print(f"  {f[0]:<16}{f[1]:<6} lead有りv<1 合計{tot:6.1f}秒  **連続最大{mx:6.1f}秒**", flush=True)
arms = {}
for lbl, tot, mx in rows:
    arms.setdefault(lbl, []).append((tot, mx))
print()
for lbl, e in arms.items():
    print(f"  {lbl:<6} n={len(e)}  合計 平均{st.mean(x[0] for x in e):6.1f}秒"
          f"  連続最大 平均{st.mean(x[1] for x in e):6.1f}秒"
          f" / 最悪{max(x[1] for x in e):6.1f}秒")
