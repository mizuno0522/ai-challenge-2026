#!/usr/bin/env python3
"""Pure Pursuit をシミュレータ抜きで評価する（isolated test）。

なぜ要るのか
------------
ハイブリッドの残る課題が「壁ペナルティ16件・壁の内側8.78%」で、追い越し中に PP が
運転している区間で壁へ寄っていると見られる。実機の A/B は分散が大きく
（同じ設定でペナルティ 2〜9件、しかも相手を決定論的にしても縮まない）、
この規模の差を詰められない。

`mppi_isolated.py` / `recovery_isolated.py` と同じ手法。復帰の試験では
「脱出条件が原理的に成立しない」という致命的な欠陥を数秒で見つけられた。

⚠️ ここは C++ の simple_pure_pursuit と**同じ計算**を写している（注視点の線分補間、
ヨー角、ゲイン、速度・加速度の上限）。挙動を変えたら両方直すこと。
絶対値は AWSIM とは違う（物理・操舵遅れ・測位ノイズが無い）が、設定の優劣は分かる。

使い方:
    python3 pp_isolated.py
    python3 pp_isolated.py --sweep gain 0.2 0.3 0.5 0.8
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

_PKG = Path(__file__).resolve().parent.parent
CSV = _PKG / "env/final_ver3/traj_mincurv_opt2.csv"

WHEEL_BASE = 1.087
GAIN = 1.639          # steering_tire_angle_gain_var（実機の launch と同じ）
HARD_SPEED = 9.6      # hard_speed_limit [m/s]
ACCEL_LIMIT = 1.37
# 【操舵遅れとレート制限は必須・2026-08-02 これを入れずに最適化して失敗した】
# 遅れ無しのモデルだと Pure Pursuit のトレードオフの片側しか写らない:
#   注視距離が長い -> コーナーをショートカットして膨らむ（遅れ無しでも見える）
#   注視距離が短い -> 遅れに敏感になり振動する（**遅れが無いと見えない**）
# 実際、遅れ無しで「短いほど良い」と結論して gain 0.15/min 1.5 を実機に入れたら
# ペナルティ 16 -> 18件、復帰 2 -> 7回、スタック 475tick と悪化した。
# AWSIM の vehicle.yaml: steerDelayTime 0.1s, maxSteerRate 80deg/s = 1.40rad/s。
STEER_DELAY_SEC = 0.1
STEER_RATE_MAX = 1.40
# 測位ノイズ。注視距離を短くすると誤差の角度換算が拡大するので、
# 「短いほど良い」の片側だけにならないために要る。
# EKF 出力の実測は取っていないので暫定値。ここを変えると最適値が動くので、
# 実機と食い違ったらまずこの2つを疑うこと。
POSE_NOISE_M = 0.03
YAW_NOISE_RAD = 0.01
CONTROL_HZ = 40.0        # セレクタの publish 周期に合わせる（従来は 100Hz で回していた）


def load():
    raw = np.loadtxt(CSV, delimiter=",", skiprows=1)
    return raw[:, 1], raw[:, 2], raw[:, 3], raw[:, 4], raw[:, 5]   # x,y,psi,kappa,v


def offset_path(x, y, psi, d):
    """参照線を法線方向に d[i] だけずらした経路（追い越しの横シフトを模す）。"""
    return x - np.sin(psi) * d, y + np.cos(psi) * d


def pure_pursuit(px, py, pv, gain, min_dist, state):
    """C++ 版と同じ計算。戻り値は (操舵指令[rad], 目標速度)。"""
    x, y, yaw, v = state
    # 最寄り点
    i = int(np.argmin((px - x) ** 2 + (py - y) ** 2))
    target_v = min(pv[i], HARD_SPEED)
    ld = gain * target_v + min_dist
    # 後輪中心（ヨー角で計算する。z成分を角度として使っていたのは実装バグで修正済み）
    rx = x - WHEEL_BASE / 2.0 * math.cos(yaw)
    ry = y - WHEEL_BASE / 2.0 * math.sin(yaw)
    n = len(px)
    j = i
    for k in range(n):
        j = (i + k) % n
        if math.hypot(px[j] - rx, py[j] - ry) >= ld:
            break
    # 線分上で補間する（量子化で操舵が階段状になるのを防ぐ）
    jp = (j - 1) % n
    d_prev = math.hypot(px[jp] - rx, py[jp] - ry)
    d_next = math.hypot(px[j] - rx, py[j] - ry)
    lx, ly = px[j], py[j]
    if abs(d_next - d_prev) > 1e-6:
        t = min(1.0, max(0.0, (ld - d_prev) / (d_next - d_prev)))
        lx = px[jp] + t * (px[j] - px[jp])
        ly = py[jp] + t * (py[j] - py[jp])
    alpha = math.atan2(ly - ry, lx - rx) - yaw
    steer = GAIN * math.atan2(2.0 * WHEEL_BASE * math.sin(alpha), ld)
    return steer, target_v


def run(gain=0.3, min_dist=2.5, offset=0.0, steps=2500, dt=1 / 100.0, seed=0):
    """offset[m] だけ横にずらした経路を追わせ、追従品質を測る。"""
    x, y, psi, kappa, v_ref = load()
    d = np.full_like(x, offset)
    px, py = offset_path(x, y, psi, d)
    st = np.array([px[10], py[10], psi[10], 5.0])
    ctes, steers, vs = [], [], []
    # 操舵の遅れをむだ時間で表す。指令を積んで、遅れぶん前の値を実際の舵にする。
    delay_n = max(1, int(round(STEER_DELAY_SEC / dt)))
    pipe = [0.0] * delay_n
    applied = 0.0
    rng = np.random.default_rng(seed)
    ctrl_every = max(1, int(round((1.0 / CONTROL_HZ) / dt)))
    steer = 0.0
    for k in range(steps):
        if k % ctrl_every == 0:
            # 制御器が見る状態にはノイズが乗る
            noisy = np.array([st[0] + rng.normal(0, POSE_NOISE_M),
                              st[1] + rng.normal(0, POSE_NOISE_M),
                              st[2] + rng.normal(0, YAW_NOISE_RAD), st[3]])
            steer, tv = pure_pursuit(px, py, v_ref, gain, min_dist, noisy)
        else:
            i = int(np.argmin((px - st[0]) ** 2 + (py - st[1]) ** 2))
            tv = min(v_ref[i], HARD_SPEED)
        steer = max(-0.559, min(0.559, steer))          # delta_max 32deg
        pipe.append(steer); cmd = pipe.pop(0)
        # 車両側の操舵レート制限
        dmax = STEER_RATE_MAX * dt
        applied += max(-dmax, min(dmax, cmd - applied))
        steer = applied
        a = max(-ACCEL_LIMIT, min(ACCEL_LIMIT, 1.0 * (tv - st[3])))
        vv = max(0.0, st[3] + a * dt)
        yaw = st[2] + vv * math.tan(steer / GAIN) / WHEEL_BASE * dt
        st = np.array([st[0] + vv * math.cos(yaw) * dt,
                       st[1] + vv * math.sin(yaw) * dt, yaw, vv])
        # 追った経路からの横偏差
        i = int(np.argmin((px - st[0]) ** 2 + (py - st[1]) ** 2))
        dx, dy = st[0] - px[i], st[1] - py[i]
        ctes.append(math.cos(psi[i]) * dy - math.sin(psi[i]) * dx)
        steers.append(steer); vs.append(vv)
    c = np.abs(np.array(ctes)); s = np.array(steers)
    return dict(cte_p50=float(np.median(c)), cte_p95=float(np.percentile(c, 95)),
                cte_max=float(c.max()), jitter=float(np.sqrt(np.mean(np.diff(s) ** 2))),
                v_mean=float(np.mean(vs)))


def show(label, r):
    # 参照線の壁クリアランスは 1.79m（[[racing-line-opt2]]）。車体半径0.906mを引くと
    # 実質 0.88m しか余裕が無い。cte がこれを超えると壁に触れる。
    risk = "  ← 壁に触れる" if r["cte_max"] > 0.88 else ""
    print(f"{label:26s} cte p50 {r['cte_p50']:5.3f} p95 {r['cte_p95']:5.3f} "
          f"max {r['cte_max']:5.3f}  ジッタ {r['jitter']:.4f}  "
          f"平均 {r['v_mean']:4.1f}m/s{risk}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweep", nargs="+", default=None)
    ap.add_argument("--offset", type=float, default=0.0)
    args = ap.parse_args()
    if args.sweep:
        name, vals = args.sweep[0], [float(v) for v in args.sweep[1:]]
        for v in vals:
            show(f"{name}={v}", run(**{name: v}, offset=args.offset))
    else:
        print("=== 素の参照線を追う ===")
        for g, m in [(0.3, 2.5), (0.5, 3.5), (0.8, 5.0), (0.2, 2.0)]:
            show(f"gain={g} min={m}", run(gain=g, min_dist=m))
        print("\n=== 1.8m 横にずらした経路を追う（追い越し相当）===")
        for g, m in [(0.3, 2.5), (0.5, 3.5)]:
            show(f"gain={g} min={m}", run(gain=g, min_dist=m, offset=1.8))


if __name__ == "__main__":
    main()
