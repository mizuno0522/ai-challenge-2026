"""(b) 並走中の通過速度は何に抑えられているか — 横間隔 × 自車速度 の関係を実測（09-11 §112.5）。

問い: 相手の真横（|縦 gap| < 4 m）に居るとき、自車速度は横の間隔でどう変わるか。
  - 横が広いほど速いなら、MPPI の障害物コスト（カプセル/楕円）が真横で速度を抑えている
  - 横に依らず一律に遅いなら、抑えているのは戦術層の cap か走路（壁）側
使い方: python3 abeam_speed.py <mcap ...>   （荒らし走行の base 腕など。②の走行中は回さない）
"""
import collections, os, statistics as st, struct, sys
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
_l = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1)
_S, _X, _Y, _PSI = _l[:, 0], _l[:, 1], _l[:, 2], _l[:, 3]; TOT = float(_S[-1])


def frenet(x, y):
    i = int(np.argmin((_X - x) ** 2 + (_Y - y) ** 2))
    dx, dy = x - _X[i], y - _Y[i]
    lat = -np.sin(_PSI[i]) * dx + np.cos(_PSI[i]) * dy
    return float(_S[i]), float(lat)


def main(paths):
    rows = []
    for p in paths:
        ego, cmd, riv = [], [], collections.defaultdict(list)
        with open(p, "rb") as f:
            rd = make_reader(f, decoder_factories=[DecoderFactory()])
            for sch, ch, msg in rd.iter_messages(topics=["/localization/kinematic_state", "/v2x/vehicle_positions", "/control/command/control_cmd"]):
                t = msg.log_time * 1e-9
                if ch.topic.endswith("control_cmd"):
                    cmd.append((t, struct.unpack_from("<f", msg.data, 36)[0]))   # longitudinal.acceleration（stamp8+lateral16+lon.stamp8+speed4=36）
                    continue
                dec = DecoderFactory().decoder_for("cdr", sch)(msg.data)
                if ch.topic.endswith("kinematic_state"):
                    pp = dec.pose.pose.position; ego.append((t, pp.x, pp.y, dec.twist.twist.linear.x))
                else:
                    for v in (getattr(dec, "vehicles", None) or []):
                        riv[str(v.vehicle_id)].append((t, v.position.x, v.position.y))
        if not ego: continue
        E = np.array(ego); ct = np.array([c[0] for c in cmd]); ca = np.array([c[1] for c in cmd])
        R = {k: np.array(v) for k, v in riv.items()}
        for i in range(0, len(E), 5):
            t, x, y, v = E[i]
            se, le = frenet(x, y)
            for k, a in R.items():
                j = int(np.searchsorted(a[:, 0], t))
                if j >= len(a): continue
                sr, lr = frenet(a[j, 1], a[j, 2])
                along = (sr - se + TOT / 2) % TOT - TOT / 2
                if abs(along) < 4.0:
                    jj = min(j + 12, len(a) - 1)
                    vr = np.hypot(a[jj, 1] - a[j, 1], a[jj, 2] - a[j, 2]) / max(a[jj, 0] - a[j, 0], 1e-3)
                    k2 = int(np.searchsorted(ct, t)); acc = ca[min(k2, len(ca) - 1)] if len(ca) else float("nan")
                    rows.append((abs(lr - le), v, vr, acc, along))
    if not rows:
        print("真横の標本なし"); return
    print(f"真横（|縦 gap|<4 m）の標本 {len(rows)} 件")
    print(f"{'横間隔[m]':>10s} {'n':>5s} {'自車 v 中央':>10s} {'相手 v':>7s} {'加速指令':>9s}")
    for lo, hi in ((0, 1.3), (1.3, 1.6), (1.6, 1.9), (1.9, 2.3), (2.3, 3.0), (3.0, 9.9)):
        r = [z for z in rows if lo <= z[0] < hi]
        if len(r) < 10: continue
        print(f"{lo:4.1f}-{hi:<4.1f} {len(r):5d} {st.median([z[1] for z in r]):10.2f} {st.median([z[2] for z in r]):7.2f} {st.median([z[3] for z in r]):+9.2f}")
    print("読み方: 横が広いほど自車 v が上がるなら障害物コストが真横で速度を抑えている（＝(b) の的）。")
    print("        横に依らず遅く、加速指令が正なら、物理（壁/接触）か走路側が律速。")


if __name__ == "__main__":
    main(sys.argv[1:])
