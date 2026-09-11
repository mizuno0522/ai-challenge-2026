"""合成ゴースト: 参照線上を s0 から一定速度 v で走る相手 1 台の npz を作る（マイクロ土俵用・09-11）。
使い方: python3 ghost_synth.py --s0 100 --v 2.5 --dur 90 --out /tmp/g.npz   （v2x_ghost.py がそのまま読める形）
"""
import argparse, os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
l = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1); S, X, Y, PSI = l[:, 0], l[:, 1], l[:, 2], l[:, 3]; TOT = float(S[-1])
ap = argparse.ArgumentParser(); ap.add_argument("--s0", type=float, required=True); ap.add_argument("--v", type=float, default=2.5)
ap.add_argument("--dur", type=float, default=90.0); ap.add_argument("--out", required=True); ap.add_argument("--lat", type=float, default=0.0)
ap.add_argument("--id", default="d2")
# ★09-11: 線からの横ずれ[m]（左＋）。線上のゴーストは門を閉じない（②/②' 全腕 100%）ので、隙間を狭める用
a = ap.parse_args()
t = np.arange(0.0, a.dur, 1.0 / 12.0); s = (a.s0 + a.v * t) % TOT
psi = np.interp(s, S, PSI); x = np.interp(s, S, X) - a.lat * np.sin(psi); y = np.interp(s, S, Y) + a.lat * np.cos(psi)
np.savez_compressed(a.out, **{a.id: np.column_stack([t, x, y, np.zeros_like(t)])})
print(f"{a.out}: {a.id} s0={a.s0} v={a.v} {a.dur}s")
