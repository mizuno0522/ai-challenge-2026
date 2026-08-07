#!/usr/bin/env python3
"""MPC が実際に見る曲率と v_ref を、ReferencePath と同じ手順で再現する。

なぜ要るのか
------------
レースラインCSVの kappa 列や、CSVの350点から幾何的に出した曲率は、**MPC が使う値では
ない**。ReferencePath は
  1) CSVの点列を resolution(0.6m) で線形補間して打ち直し
  2) smoothing_distance(2) の移動平均で均し
  3) kappa = 隣接3点の方位差 / 前方距離
で曲率を作り直す。打ち直しで点間隔が 1.0m から 0.6m に細かくなるぶん、同じ形状でも
曲率の出方が変わる。速度は compute_speed_profile が v_max_dyn = sqrt(ay_max/|kappa|)
で決めるので、ラインを触ったときに効くのはこの kappa であって CSV の列ではない。

2026-08-07: t48 ライン（T4/T8 を壁から離した版）を作ったとき、350点の幾何で
kappa<=0.190 に抑えれば sqrt(18/0.190)=9.73 > v上限9.6 で減速しないはずだった。
ところが eval のラップが +1.2秒/周 悪化した。ここで測り直すのが目的。

使い方:
    python3 mpc_kappa.py traj_mincurv_opt2.csv traj_mincurv_t48.csv
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3")

RESOLUTION = 0.6        # config.yaml reference_path.resolution
SMOOTHING = 2           # config.yaml reference_path.smoothing_distance
AY_MAX = 18.0           # config.yaml ay_max
V_MAX = 9.6             # 実効上限（ref_vel 側の頭打ち）


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def mpc_waypoints(x, y):
    """ReferencePath._construct_path と同じ打ち直し・平滑化・曲率を再現する。"""
    wx, wy = list(x), list(y)
    wx = wx + wx[:SMOOTHING * 3]
    wy = wy + wy[:SMOOTHING * 3]
    n_wp = [max(1, int(np.hypot(wx[i + 1] - wx[i], wy[i + 1] - wy[i]) / RESOLUTION))
            for i in range(len(wx) - 1)]
    gx, gy = wx[-1], wy[-1]
    wx = [v for i in range(len(wx) - 1)
          for v in np.linspace(wx[i], wx[i + 1], n_wp[i], endpoint=False)] + [gx]
    wy = [v for i in range(len(wy) - 1)
          for v in np.linspace(wy[i], wy[i + 1], n_wp[i], endpoint=False)] + [gy]
    wx, wy = np.array(wx), np.array(wy)
    if SMOOTHING > 0:
        k = np.arange(SMOOTHING, len(wx) - SMOOTHING)
        sx = np.array([wx[i - SMOOTHING:i + SMOOTHING + 1].mean() for i in k])
        sy = np.array([wy[i - SMOOTHING:i + SMOOTHING + 1].mean() for i in k])
        wx, wy = sx, sy
    dx, dy = np.diff(wx), np.diff(wy)
    psi = np.arctan2(dy, dx)
    dist = np.hypot(dx, dy)
    kappa = np.zeros(len(wx) - 1)
    kappa[1:] = wrap(psi[1:] - psi[:-1]) / (dist[1:] + 1e-12)
    s = np.r_[0.0, np.cumsum(dist)[:-1]]
    return s, wx[:-1], wy[:-1], kappa


def main():
    names = sys.argv[1:] or ["traj_mincurv_opt2.csv", "traj_mincurv_t48.csv"]
    res = {}
    for nm in names:
        a = np.loadtxt(os.path.join(ENV, nm), delimiter=",", skiprows=1)
        s, x, y, k = mpc_waypoints(a[:, 1], a[:, 2])
        v = np.minimum(V_MAX, np.sqrt(AY_MAX / (np.abs(k) + 1e-12)))
        res[nm] = (s, x, y, k, v)
        print(f"{nm}: {len(s)}点 1周{s[-1]:.1f}m  |k|max {np.abs(k).max():.3f} "
              f"(R {1/np.abs(k).max():.2f}m)  v_ref<9.6 の点 {(v < V_MAX - 1e-6).sum()}")

    if len(names) == 2:
        a, b = res[names[0]], res[names[1]]
        print(f"\n{'コーナー':8s}{'区間':>12s}"
              f"{'|k|max 旧':>10s}{'新':>8s}{'v_ref min 旧':>13s}{'新':>8s}{'差':>8s}")
        CN = [("T1", 0, 26), ("T2", 63, 89), ("T3", 109, 132), ("T4", 153, 195),
              ("T5", 196, 206), ("T6", 213, 234), ("T7", 239, 265),
              ("T8", 258, 305), ("T9", 321, 334)]
        for nm, lo, hi in CN:
            ma = (a[0] >= lo) & (a[0] <= hi)
            mb = (b[0] >= lo) & (b[0] <= hi)
            va, vb = a[4][ma].min(), b[4][mb].min()
            print(f"{nm:8s}{f'{lo}-{hi}':>12s}"
                  f"{np.abs(a[3][ma]).max():10.3f}{np.abs(b[3][mb]).max():8.3f}"
                  f"{va:13.2f}{vb:8.2f}{vb-va:+8.2f}")
        # v_ref がどれだけの区間で落ちたか
        print(f"\nv_ref が 9.6 未満の弧長: 旧 {(a[4] < V_MAX - 1e-6).sum() * RESOLUTION:.0f}m / "
              f"新 {(b[4] < V_MAX - 1e-6).sum() * RESOLUTION:.0f}m")


if __name__ == "__main__":
    main()
