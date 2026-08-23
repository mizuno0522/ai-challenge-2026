#!/usr/bin/env python3
"""並走に**入った瞬間**を標本にして、その後10秒の進行距離を比べる。

⚠️ 「並走中の平均速度」で比べてはいけない（2026-08-24 に一度やって気付いた）:
   処置は**並走している時間そのものを変える**ので、エピソード長で条件づけた量は
   **処置後の変数で層別**することになる（コライダー）。遅ければ並走は長引き、
   その遅い秒が分母にも分子にも入る。
   ＝ 標本は**入った瞬間**に固定し、outcome は**固定窓**で測る。
"""
import math, sys, statistics as st, random
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

LONG, LAT, WIN = 3.0, 2.5, 10.0


def onsets(run, p=1):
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
            o = dec[sch.name](m.data)
            t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                q = o.pose.pose.orientation
                T.append(t); V.append(o.twist.twist.linear.x)
                X.append(o.pose.pose.position.x); Y.append(o.pose.pose.position.y)
                PSI.append(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y ** 2 + q.z ** 2)))
            else:
                RT.append(t); RP.append([(v.position.x, v.position.y) for v in o.vehicles])
    if len(T) < 50 or not RT:
        return []
    T = np.array(T); V = np.array(V); RTa = np.array(RT)
    dt = np.clip(np.diff(T, prepend=T[0]), 0, 0.2)
    ov = np.zeros(len(T), bool)
    for k in range(len(T)):
        j = int(np.argmin(np.abs(RTa - T[k])))
        if abs(RTa[j] - T[k]) > 0.5:
            continue
        c, s = math.cos(PSI[k]), math.sin(PSI[k])
        for ox, oy in RP[j]:
            dx, dy = ox - X[k], oy - Y[k]
            if abs(c * dx + s * dy) <= LONG and abs(-s * dx + c * dy) <= LAT:
                ov[k] = True
                break
    out = []
    prev_end = -1e9
    for k in range(1, len(T)):
        if not ov[k] or ov[k - 1]:
            continue
        if T[k] - prev_end < 2.0:      # 直前の窓と重ならないように間引く
            continue
        sel = (T >= T[k]) & (T < T[k] + WIN)
        if T[-1] - T[k] < WIN * 0.9:
            continue
        prev_end = T[k] + WIN
        w, v = dt[sel], V[sel]
        out.append(dict(dist=float((v * w).sum()), vmin=float(v.min()),
                        v_entry=float(V[k]),
                        slow=float(w[v < 2.0].sum())))
    return out


rows = {}
for line in open(sys.argv[1]):
    f = line.split("\t")
    run, lbl = f[0], f[1]
    o = onsets(run)
    rows.setdefault(lbl, []).extend(o)
    print(f"  {run} {lbl:<6} 入り{len(o):3d}回  10秒進行 中央"
          f"{(st.median(x['dist'] for x in o) if o else float('nan')):6.1f}m", flush=True)

print(f"\n  {'腕':<7}{'標本':>5}{'10秒進行 平均':>14}{'中央':>8}{'入口v':>8}"
      f"{'10秒でv<2の秒':>14}{'20m未満の割合':>14}")
res = {}
for lbl, o in rows.items():
    dist = [x["dist"] for x in o]
    res[lbl] = dist
    print(f"  {lbl:<7}{len(o):5d}{st.mean(dist):14.1f}{st.median(dist):8.1f}"
          f"{st.mean(x['v_entry'] for x in o):8.2f}"
          f"{st.mean(x['slow'] for x in o):14.2f}"
          f"{100*sum(1 for d in dist if d < 20)/len(dist):13.1f}%")

a, b = res.get("BASE", []), res.get("HOLD3", [])
if a and b:
    diff = st.mean(b) - st.mean(a)
    random.seed(0)
    bs = sorted(st.mean(random.choices(b, k=len(b))) - st.mean(random.choices(a, k=len(a)))
                for _ in range(20000))
    lo, hi = bs[500], bs[19499]
    # 並べ替え検定
    pool = a + b
    cnt = 0
    for _ in range(20000):
        random.shuffle(pool)
        if abs(st.mean(pool[:len(b)]) - st.mean(pool[len(b):])) >= abs(diff):
            cnt += 1
    print(f"\n  HOLD3 − BASE = {diff:+.2f} m / 10秒   95%CI [{lo:+.2f},{hi:+.2f}]"
          f"   並べ替え p={cnt/20000:.3f}")
