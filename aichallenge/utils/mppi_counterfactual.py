#!/usr/bin/env python3
"""実ログの「MPCが壁に寄った瞬間」を MPPI のソルバに食わせて、指令の違いを見る。

なぜこの形か（2026-08-22）
--------------------------
交通ありの結果指標では決着しない。ピアが**同一設定で6ペア**（処置ゼロ）走らせた結果、
隅p10 で σ_diff=**0.444**、0.15m の検出に **69ペア≒17時間**。さらに**順序効果**があり
（2本目が平均 +0.334m 良い）、順序を固定した paired design は処置と交絡する。

そこで走行の分散に一切依存しない形へ戻す:
    実ログから「MPC が壁に寄った tick」を抜き、**その瞬間の状態・相手・指令**を
    MPPI のソルバへ渡して、**MPPI が何を指令するか**を直接見る。

⚠️ 反実仮想の限界: MPPI ならそもそもその状態に至らない。答えられるのは
   「**MPC が壁ぎりぎりを通った場面で、MPPI は別の解を出すか**」という狭い問いだけ。
   「MPPI のほうが安全」の証明にはならない。

⚠️ 前提として使える実測（ピア・クラウド12走行・壁接触66件）:
   接触直前2秒の走行距離は中央 **2.77m**・83%が2m以上 ＝ 止まって押し付けられているのではなく
   **動きながら寄っている**。だから「その瞬間の指令」を見ることに意味がある。

使い方:
    python3 mppi_counterfactual.py <run_dir> [--thresh 0.4]
"""
import argparse
import math
import os
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

PKG = ("/home/mizuno/aichallenge-racingkart/aichallenge/workspace/src/aichallenge_submit/"
       "multi_purpose_mpc_ros")
sys.path.insert(0, PKG)
sys.path.insert(0, PKG + "/scripts")
ENV = PKG + "/env/final_ver3/"

_occ = np.array(Image.open(ENV + "occupancy_grid_map.pgm")) < 128
_H, _W = _occ.shape
_RES, _OX, _OY = 0.1, 89608.69387016428, 43117.15165326744
_DIST = distance_transform_edt(~_occ) * _RES
CORNERS = [(1.554, 0.650), (1.554, -0.650), (-0.510, 0.650), (-0.510, -0.650)]


def _clr(x, y):
    c = np.clip(((np.asarray(x) - _OX) / _RES).astype(int), 0, _W - 1)
    r = np.clip((_H - 1 - (np.asarray(y) - _OY) / _RES).astype(int), 0, _H - 1)
    return _DIST[r, c]


def corner_clearance(x, y, psi):
    out = 9.0
    for dx, dy in CORNERS:
        out = min(out, float(_clr(x + dx * math.cos(psi) - dy * math.sin(psi),
                                  y + dx * math.sin(psi) + dy * math.cos(psi))))
    return out


def load(run):
    bag = f"{run}/d1/rosbag2_autoware/rosbag2_autoware_0.mcap"
    T, X, Y, P, V, R = [], [], [], [], [], []
    riv = []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = {}
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/v2x/vehicle_positions"]):
            if sch.name not in dec:
                dec[sch.name] = DecoderFactory().decoder_for("cdr", sch)
            d = dec[sch.name](m.data)
            t = m.log_time * 1e-9
            if ch.topic.endswith("kinematic_state"):
                p, q = d.pose.pose.position, d.pose.pose.orientation
                T.append(t); X.append(p.x); Y.append(p.y)
                P.append(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                    1 - 2 * (q.y * q.y + q.z * q.z)))
                V.append(d.twist.twist.linear.x)
            else:
                riv.append((t, [(v.position.x, v.position.y) for v in d.vehicles]))
    return (np.array(T), np.array(X), np.array(Y), np.array(P), np.array(V), riv)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--thresh", type=float, default=0.4,
                    help="この余裕[m]を下回った tick を「壁に寄った瞬間」とする")
    ap.add_argument("--max", type=int, default=60)
    a = ap.parse_args()

    import mppi_overtake_iso as O
    from multi_purpose_mpc_ros.core.mppi import MPPIConfig, MPPI
    ref = O.load_ref()
    cfg = MPPIConfig(seed=0, v_cmd_max=12.5, rollout_a_max=0.50,
                     steer_realize_gain=0.515 * 1.639, steer_tau=0.25)
    mppi = MPPI(cfg, ref)

    T, X, Y, P, V, riv = load(a.run.rstrip("/"))
    clr = np.array([corner_clearance(X[i], Y[i], P[i]) for i in range(len(T))])
    tight = np.where((clr < a.thresh) & (V > 1.0))[0]
    print(f"{a.run.split('/')[-1]}: 全{len(T)}tick 中、余裕<{a.thresh}m かつ v>1.0 が {len(tight)}件")
    if not len(tight):
        return
    rt = np.array([r[0] for r in riv]) if riv else np.array([])

    rows = []
    for i in tight[:: max(1, len(tight) // a.max)][:a.max]:
        rivals = None
        if len(rt):
            j = int(np.argmin(np.abs(rt - T[i])))
            if abs(rt[j] - T[i]) < 0.5 and riv[j][1]:
                rivals = [(rx, ry, 0.0, 0.0) for rx, ry in riv[j][1]]
        st = np.array([X[i], Y[i], P[i], V[i]])
        d0 = math.atan(0.0)
        steer, acc, pred = mppi.solve(st, rivals, steer0=d0)
        # MPPI が指令する軌道の隅余裕。⚠️ 姿勢は「現在地からの弦」ではなく
        # **軌道上の連続2点**から取る（弦だと旋回中に姿勢を最大で半角ぶん誤る）。
        prof = []
        for k in range(1, len(pred)):
            px, py = pred[k]
            qx, qy = pred[k - 1]
            psi_k = math.atan2(py - qy, px - qx) if (px - qx or py - qy) else P[i]
            prof.append(corner_clearance(px, py, psi_k))
        if not prof:
            continue
        k1 = min(len(prof) - 1, int(round(1.0 / cfg.rollout_dt)) - 1)
        rows.append((clr[i], V[i], prof[k1], min(prof), steer))
    r = np.array(rows)
    print(f"  抽出 {len(r)}件（v 中央 {np.median(r[:,1]):.2f}m/s）")
    print(f"  実測の隅余裕（その瞬間）      中央 {np.median(r[:,0]):.2f}m")
    print(f"  MPPI が指令した1秒先の隅余裕  中央 {np.median(r[:,2]):.2f}m  "
          f"改善 {100*np.mean(r[:,2] > r[:,0]):.0f}%")
    print(f"  MPPI 軌道の**最小**隅余裕     中央 {np.median(r[:,3]):.2f}m  "
          f"改善 {100*np.mean(r[:,3] > r[:,0]):.0f}%   ← こちらが本命")
    print(f"  MPPI の舵指令 |δ| 中央 {np.median(np.abs(r[:,4])):.3f} rad")
    print("  ⚠️ 反実仮想。MPPI ならそもそもこの状態に至らないので、"
          "「別の解を出すか」までしか言えない")


if __name__ == "__main__":
    main()
