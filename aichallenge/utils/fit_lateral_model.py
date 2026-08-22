#!/usr/bin/env python3
"""MPPI のロールアウトに足すべき横運動の項を、**実測から同定**する。

なぜこれが要るか（2026-08-22）
------------------------------
MPPI の予測誤差は **|ay| とともに増える**（実測: 5-7m/s で 0.233→0.408m、
7-9m/s で 0.257→0.666m）。速度でなく**横加速度**で悪化する ＝ 運動学自転車が
横滑りを持たないため、と読める。壁が問題になるのはカーブなので場所も一致する。

⚠️ ただし**素朴なアンダーステア勾配は、こちらの実測が既に否定している**。
   ψ̇ = v·tan(δ)/(L + K·v²) は、**固定速度では δ に依らない一定倍率**にしかならない。
   一方 A1 は「実現/ワイヤ の傾き 0.515 が **速度帯 1-3 / 3-5 / 5-6.5 / 6.5-12 で
   ほぼ一定**」を測っている。K>0 なら傾きは速度とともに落ちるはずで、落ちていない。
   ＝ **K ≈ 0。アンダーステア勾配では説明できない。**

残る候補は「**固定速度でも |δ|（=|ay|）が大きいほど効率が落ちる**」形＝タイヤの飽和:
    ψ̇ = v·tan(δ)/L · 1/(1 + c·|ay_kin|)      ay_kin = v²·tan(δ)/L
これは速度を固定しても δ で効くので、A1 の「傾き一定」と両立する。

このスクリプトは3つのモデルを**同じデータ**で比べ、係数を最小二乗で出す:
    M0 運動学のみ           ψ̇ = v·tan(δ)/L
    M1 アンダーステア勾配   ψ̇ = v·tan(δ)/(L + K·v²)
    M2 飽和                 ψ̇ = v·tan(δ)/L / (1 + c·|ay_kin|)
δ は A1 の較正（実現タイヤ角 = 0.515 × ワイヤ、τ=0.25s）で作る。

⚠️ 当てはまりが良いだけでは採らない。**M0 に対する改善が |ay| の大きい側で出ているか**を
   見ること（そこが壁の起きる場所で、そこが直らなければ意味がない）。

使い方: python3 fit_lateral_model.py <run_dir> [run_dir ...]
"""
import argparse, math, struct
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

L, PLANT_GAIN, TAU = 1.087, 0.515, 0.25


def load(run):
    S, C = [], []
    with open(f"{run}/d1/rosbag2_autoware/rosbag2_autoware_0.mcap", "rb") as f:
        rd = make_reader(f, decoder_factories=[DecoderFactory()]); dec = None
        for sch, ch, m in rd.iter_messages(topics=["/localization/kinematic_state",
                                                   "/control/command/control_cmd"]):
            t = m.log_time * 1e-9
            if ch.topic.endswith("control_cmd"):
                if len(m.data) >= 24: C.append((t, struct.unpack_from("<f", m.data, 20)[0]))
                continue
            if dec is None: dec = DecoderFactory().decoder_for("cdr", sch)
            d = dec(m.data)
            S.append((t, d.twist.twist.linear.x, d.twist.twist.angular.z))
    return np.array(S), np.array(C)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    V, WZ, D = [], [], []
    for run in a.runs:
        S, C = load(run.rstrip("/"))
        if not len(S) or not len(C): continue
        t, v, wz = S[:, 0], S[:, 1], S[:, 2]
        wire = np.interp(t, C[:, 0], C[:, 1])
        d = 0.0; dr = np.zeros(len(t))
        for i in range(1, len(t)):
            dt = min(0.2, max(1e-3, t[i] - t[i-1]))
            d += (PLANT_GAIN * wire[i] - d) * min(1.0, dt / TAU)
            dr[i] = d
        ok = v > 3.0                      # 低速は atan/推定が暴れる帯なので除く
        V.append(v[ok]); WZ.append(wz[ok]); D.append(dr[ok])
    v = np.concatenate(V); wz = np.concatenate(WZ); d = np.concatenate(D)
    td = np.tan(d)
    kin = v * td / L                       # M0 の予測ヨーレート
    ay = v * kin                           # 運動学が期待する横加速度

    def report(name, pred, extra=""):
        e = pred - wz
        hi = np.abs(ay) >= np.percentile(np.abs(ay), 75)
        print(f"  {name:22s} RMS {np.sqrt(np.mean(e**2)):.4f}  "
              f"|ay|上位25% の RMS {np.sqrt(np.mean(e[hi]**2)):.4f}  {extra}")
        return np.sqrt(np.mean(e[hi]**2))

    print(f"n={len(v)}  v中央 {np.median(v):.2f}  |ay|中央 {np.median(np.abs(ay)):.2f} m/s²")
    base = report("M0 運動学のみ", kin)
    # M1: wz = v*td/(L+K v^2)  →  v*td/wz = L + K v^2 を最小二乗
    m = np.abs(wz) > 0.05
    Kfit = np.polyfit(v[m]**2, v[m]*td[m]/wz[m], 1)[0]
    report("M1 アンダーステア勾配", v*td/(L + Kfit*v**2), f"K={Kfit:+.5f}")
    # M2: wz = kin/(1+c|ay|)  →  kin/wz - 1 = c|ay|
    cfit = float(np.dot(np.abs(ay[m]), kin[m]/wz[m]-1.0) / np.dot(np.abs(ay[m]), np.abs(ay[m])))
    hi2 = report("M2 飽和", kin/(1.0 + cfit*np.abs(ay)), f"c={cfit:+.5f}")
    print(f"\n  → |ay|上位25% で M2 が M0 を {100*(1-hi2/base):+.1f}% 改善")
    print("  ⚠️ 改善が小さい／負なら**採らない**。推測で入れると退行する"
          "（過去 推測ベースの試行は 5件中4件が退行）")


if __name__ == "__main__":
    main()
