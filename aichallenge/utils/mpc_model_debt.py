#!/usr/bin/env python3
"""MPC が「自分の予測」と「実車」でどれだけ違う道を通るか、走行ゼロで測る。

なぜこの形か（2026-08-22）
--------------------------
交通ありの結果指標は決着しない（σ_diff=0.444・69ペア・順序効果+0.334m）。
そこで機構へ戻る。コードを読んで確定した非対称は3つ:

  ① MPC のモデルは舵アクチュエータを持たない
     spatial_bicycle_models.py:244  psi_dot = v/L * tan(delta)   ← delta は即時に実現する前提
     実プラントは **実現タイヤ角 = 0.515 x ワイヤ指令, τ=0.25s**（A1・R²=0.99）
     ワイヤ = 内部δ x 1.639 なので、MPC の内部δに対する実現比は **0.844**。
     ＝ MPC は自分が出した舵の **18% 多め**が、しかも **遅れなしで**効くと思っている。

  ② R = [v, delta] = [1e5, **0.0**]（config.yaml:152）＝ 舵にコストが無い。
     さらに MPC.py に舵の変化率制約が無い。上限は delta_max_deg=32 だけ。

  ③ MPPI のロールアウトは①を較正済み（steer_realize_gain=0.515*1.639, steer_tau=0.25）

これが効く理由: MPC はコリドーを **予測軌道への硬い制約**として掛ける。
予測が外れていれば、制約は**実車が通らない軌道**の上で満たされている。
A1 の実測では、ゲインを直しても τ を無視すると 1秒先で 中央0.38m / p90 1.17m ずれる。
コリドーの余裕は片側 0.906m しかない。

⚠️ これは「MPPI が優れている」の証明ではない。**アクチュエータを model に入れる**という
   改善であって、MPC にも同じことができる。言えるのは「最適化器の選択より
   アクチュエータのモデル化のほうが効いている可能性が高い」まで。

★ 本体の検定（doc L3640 の未実施項目）
   「指令より内側」の量が **オフセットのランプ速度** と相関するか、
   **|舵指令|（=曲率）** と相関するか。後者なら**定常ゲイン不足**が主因で、
   τ（遅れ）ではない。両者は処方が違う:
       定常ゲイン不足 → gain_var を 1.639→1.94 へ（閉ループゲイン+18%・要検証）
       遅れ           → モデルに τ を入れる（予測の話で、ゲインでは直らない）

使い方: python3 mpc_model_debt.py <run_dir> [run_dir ...]
"""
import argparse
import math
import struct
import sys

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

L = 1.087
GAIN_VAR = 1.639      # config: 内部δ -> ワイヤ
PLANT_GAIN = 0.515    # A1 実測: 実現タイヤ角 / ワイヤ
TAU = 0.25            # A1 実測


def read_run(run):
    """(t, x, y, psi, v, wz) と (t, wire_steer) を返す。

    ⚠️ /control/command/control_cmd は schema encoding が ros2idl で mcap_ros2 が
    デコードできない（A1 で判明）。固定長なので CDR を直接読む（offset 20）。
    """
    bag = f"{run}/d1/rosbag2_autoware/rosbag2_autoware_0.mcap"
    S, C = [], []
    with open(bag, "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()])
        dec = None
        for sch, ch, m in rd.iter_messages(
                topics=["/localization/kinematic_state", "/control/command/control_cmd"]):
            t = m.log_time * 1e-9
            if ch.topic.endswith("control_cmd"):
                if len(m.data) >= 24:
                    C.append((t, struct.unpack_from("<f", m.data, 20)[0]))
                continue
            if dec is None:
                dec = DecoderFactory().decoder_for("cdr", sch)
            d = dec(m.data)
            p, q = d.pose.pose.position, d.pose.pose.orientation
            S.append((t, p.x, p.y,
                      math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z)),
                      d.twist.twist.linear.x, d.twist.twist.angular.z))
    return np.array(S), np.array(C)


def analyse(run):
    S, C = read_run(run.rstrip("/"))
    if not len(S) or not len(C):
        print(f"{run}: データ不足 (state={len(S)} cmd={len(C)})")
        return None
    t, v, wz = S[:, 0], S[:, 4], S[:, 5]
    # 実現タイヤ角。v が小さいと atan(wz*L/v) が暴れるので v>2.0 に限る
    ok = v > 2.0
    realized = np.full(len(t), np.nan)
    realized[ok] = np.arctan(wz[ok] * L / v[ok])
    wire = np.interp(t, C[:, 0], C[:, 1])

    # 遅れを入れた「ワイヤから期待される実現角」（一次遅れ・実測 dt）
    exp_lag = np.zeros(len(t))
    d = 0.0
    for i in range(1, len(t)):
        dt = min(0.2, max(1e-3, t[i] - t[i - 1]))
        d += (PLANT_GAIN * wire[i] - d) * min(1.0, dt / TAU)
        exp_lag[i] = d

    m = ok & np.isfinite(realized)
    print(f"\n=== {run.split('/')[-1]}  ({m.sum()} tick, v>2.0) ===")

    # 【MPPI の steer0 飽和チェック・2026-08-22】mppi_controller は遅れの初期値を
    # atan(wz*L/v) で逆算する（v>1.0 のときだけ）。atan の値域 ±1.571rad に対し
    # delta_max=0.559rad なので、低速×高ヨーレートでは**物理上限を超えた初期値**が入る。
    # 全 K 本のロールアウトが最初の 3τ を「あり得ない舵」で始めることになる。
    # ⚠️ 機構が実在するかは発火**率**でなく実データで確かめる（fc45cf5 で clamp 済み）。
    DMAX = math.radians(32.0)
    g = v > 1.0                      # ノード側のガードと同じ条件
    if g.sum():
        s0 = np.arctan(wz[g] * L / v[g])
        sat = np.abs(s0) > DMAX
        print(f"  [MPPI steer0] v>1.0 の {g.sum()} tick 中、|atan(wz*L/v)| > delta_max が "
              f"**{sat.sum()} tick ({100*sat.mean():.1f}%)**  最大 {np.max(np.abs(s0)):.3f} rad "
              f"(= 上限の {np.max(np.abs(s0))/DMAX:.1f} 倍)")
    print(f"  実現 / ワイヤ の傾き          {np.polyfit(wire[m], realized[m], 1)[0]:.3f}"
          f"   (A1 実測 0.515)")
    print(f"  遅れモデルの残差 中央/p90     "
          f"{np.median(np.abs(realized[m]-exp_lag[m])):.4f} / "
          f"{np.percentile(np.abs(realized[m]-exp_lag[m]),90):.4f} rad")

    # ★ 本体: 「指令より内側」の不足量 = MPC 内部δ - 実現角
    #    内部δ = wire / GAIN_VAR
    inner = wire / GAIN_VAR
    # ⚠️ **符号で相殺する**（2026-08-22 に一度これで誤った）。左旋回と右旋回で
    # inner-realized の符号が逆になるので、生の中央値は |wire| で層化しても ~0 になる。
    # 見たいのは「**指令した向きに対して**どれだけ実現が足りないか」なので sign を掛ける。
    short = np.sign(wire[m]) * (inner[m] - realized[m])   # 正 = 指令方向に実現が足りない
    # 遅れ由来を除いた「定常ぶん」: 遅れモデルが説明する量を引く
    steady = np.sign(wire[m]) * (exp_lag[m] - realized[m])  # 遅れモデルでも説明できない残り
    aw = np.abs(wire[m])
    slope = np.polyfit(wire[m], realized[m], 1)[0]
    print(f"  δ不足 (指令方向) 中央        {np.median(short):+.4f} rad")
    print(f"     定常ゲイン不足だけなら期待 {(1/GAIN_VAR - slope)*np.median(np.abs(wire[m])):+.4f} rad"
          f"  (= (1/1.639 - {slope:.3f}) x |wire|中央 {np.median(np.abs(wire[m])):.3f})")
    print(f"  |ワイヤ指令| との相関         r={np.corrcoef(aw, short)[0,1]:+.3f}"
          f"   ← 高いなら定常ゲイン不足")
    print(f"  遅れモデル残差との相関        r={np.corrcoef(aw, np.abs(steady))[0,1]:+.3f}")
    # 舵の大きさで層化（定常ゲイン不足なら不足量が |δ| に比例＝比が一定）。
    # ⚠️ ピアの指摘（2026-08-22）: **|wire| が大きい場面はカーブ中で速度も低い**ので、
    #    帯と速度が交絡する。**速度で層化してから** |wire| の帯を切る。
    #    （ピアは同日、時間でそろえた交絡で符号を誤り、距離でそろえて反転させている）
    vv = v[m]
    print(f"  {'v帯':>10} {'|wire|帯':>13} {'n':>6} {'δ不足中央':>11} {'不足/|wire|':>12}")
    for vlo, vhi in [(2.0, 4.0), (4.0, 6.0), (6.0, 20.0)]:
        vb = (vv >= vlo) & (vv < vhi)
        for lo, hi in [(0.0, 0.05), (0.05, 0.10), (0.10, 0.20), (0.20, 0.40), (0.40, 9.0)]:
            b = vb & (aw >= lo) & (aw < hi)
            if b.sum() < 30:
                continue
            print(f"  {vlo:4.1f}-{vhi:<5.1f} {lo:5.2f}-{hi:<7.2f} {b.sum():6d}"
                  f" {np.median(short[b]):+11.4f}"
                  f" {np.median(short[b])/max(1e-6,np.median(aw[b])):+12.3f}")
    return short, aw, vv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    for r in a.runs:
        try:
            analyse(r)
        except Exception as e:
            print(f"{r}: {type(e).__name__}: {e}")
    print("\n⚠️ 判定は **同じ v帯の中で** |wire| 帯を見比べること（帯と速度は交絡する）。")
    print("   同じv帯で「不足/|wire|」が帯によらず一定 → **定常ゲイン不足**"
          "（処方 gain_var 1.639->1.94）")
    print("   同じv帯で帯とともに増える／無相関         → **遅れ側**（処方 モデルに τ）")


if __name__ == "__main__":
    main()
