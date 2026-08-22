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
    T, X, Y, P, V, WZ = [], [], [], [], [], []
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
                WZ.append(d.twist.twist.angular.z)
                P.append(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                    1 - 2 * (q.y * q.y + q.z * q.z)))
                V.append(d.twist.twist.linear.x)
            else:
                riv.append((t, [(v.position.x, v.position.y) for v in d.vehicles]))
    return (np.array(T), np.array(X), np.array(Y), np.array(P), np.array(V),
            np.array(WZ), riv)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--thresh", type=float, default=0.4,
                    help="この余裕[m]を下回った tick を「壁に寄った瞬間」とする")
    ap.add_argument("--max", type=int, default=60)
    ap.add_argument("--lead", type=float, default=1.2,
                    help="接触イベントの何秒前を「approach」として取るか。"
                         "τ=0.25s の 3τ=0.75秒より前にすること")
    ap.add_argument("--warmup", type=int, default=6,
                    help="各標本で u_nom をリセットしてから回す回数（凍結状態で収束させる）")
    ap.add_argument("--vmin", type=float, default=3.0,
                    help="approach 時点の速度の下限。低いと押し付け状態を拾う")
    a = ap.parse_args()

    import mppi_overtake_iso as O
    from multi_purpose_mpc_ros.core.mppi import MPPIConfig, MPPI
    ref = O.load_ref()
    cfg = MPPIConfig(seed=0, v_cmd_max=12.5, rollout_a_max=0.50,
                     steer_realize_gain=0.515 * 1.639, steer_tau=0.25)
    mppi = MPPI(cfg, ref)

    T, X, Y, P, V, WZ, riv = load(a.run.rstrip("/"))
    clr = np.array([corner_clearance(X[i], Y[i], P[i]) for i in range(len(T))])

    # ⚠️ **接触の瞬間を取ってはいけない**（2026-08-22 に一度これで失敗した）。
    # 余裕<閾値 の tick をそのまま拾うと、中央が「余裕0.00m・v=1.39m/s」＝
    # **接触後に壁へ押し付けられている状態**で埋まる。それは原因でなく結果。
    # ピアの実測（接触直前2秒の走行距離 中央2.77m）とも整合する形で、
    # **接触イベントの立ち下がりを検出し、その `lead` 秒前**を取る。
    ev = np.where((clr[1:] < a.thresh) & (clr[:-1] >= a.thresh))[0] + 1
    tight = []
    for e in ev:
        j = int(np.searchsorted(T, T[e] - a.lead))
        if 0 <= j < len(T) and V[j] > a.vmin:
            tight.append(j)
    tight = np.array(sorted(set(tight)), dtype=int)
    print(f"{a.run.split('/')[-1]}: 接触イベント {len(ev)}件 → "
          f"{a.lead:.1f}秒前で v>{a.vmin} が {len(tight)}件"
          f"（余裕<{a.thresh}m の生tickは {(clr<a.thresh).sum()}件だが**結果側**なので使わない）")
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
        # ⚠️ **u_nom は solve をまたいで持ち越される**（core/mppi.py:584 で1つシフト）。
        # 実機では状態が連続なので正しい warm start だが、**無関係な tick を飛び飛びに
        # 食わせるここでは前の解が残って汚染する**（最初の実行で舵指令の中央が
        # 0.512rad ＝ delta_max 0.559 のほぼ張り付きになり、それで気付いた）。
        # 各標本の前に u_nom を初期状態へ戻し、同じ状態で数回回して収束させる。
        # ⚠️ 凍結状態での反復は実機の warm start とは別物。「その状態に対する
        #    自己無撞着な解」であって「実機がそのとき出す指令」ではない。
        mppi.u_nom = np.zeros((cfg.horizon, 2))
        mppi.u_nom[:, 1] = cfg.v_max
        steer0 = math.atan(WZ[i] * 1.087 / V[i]) if V[i] > 1.0 else 0.0
        steer0 = float(np.clip(steer0, -cfg.delta_max, cfg.delta_max))
        for _ in range(a.warmup):
            steer, acc, pred = mppi.solve(st, rivals, steer0=steer0)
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
        # MPC が**同じ窓で実際に**達成した最小隅余裕（ロールアウト長ぶん先まで）
        thor = cfg.rollout_dt * cfg.horizon
        w = (T >= T[i]) & (T <= T[i] + thor)
        mpc_min = float(np.min(clr[w])) if w.any() else float(clr[i])
        rows.append((clr[i], V[i], min(prof), mpc_min, steer))
    r = np.array(rows)
    print(f"  抽出 {len(r)}件（approach時点の v 中央 {np.median(r[:,1]):.2f}m/s）")
    print(f"  approach時点の実測 隅余裕     中央 {np.median(r[:,0]):.2f}m")
    thor = cfg.rollout_dt * cfg.horizon
    print(f"  同じ窓({thor:.2f}秒)で MPC が**実際に**通った最小  中央 {np.median(r[:,3]):.2f}m")
    print(f"  同じ状態から MPPI が**計画する**最小            中央 {np.median(r[:,2]):.2f}m")
    print(f"  MPPI の計画が MPC の実績より広い割合            {100*np.mean(r[:,2] > r[:,3]):.0f}%")
    print(f"  MPPI の舵指令 |δ| 中央 {np.median(np.abs(r[:,4])):.3f} rad "
          f"(delta_max {cfg.delta_max:.3f})")
    print("  ⚠️ **計画 対 実績**の比較なので MPC に不利。計画は必ず楽観側に出る。")
    print("     ただし MPPI のロールアウトは較正済み(gain 0.844 + tau 0.25)で、MPC のモデルは")
    print("     未較正。**計画と実績の乖離そのものが両者で違う**ことが論点。")
    print("  ⚠️ 反実仮想。MPPI ならそもそもこの状態に至らないので、"
          "「別の解を出すか」までしか言えない")


if __name__ == "__main__":
    main()
