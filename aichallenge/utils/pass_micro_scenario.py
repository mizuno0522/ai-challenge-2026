"""追い越しマイクロ土俵のシナリオ: 自車を参照線上 s_ego に置き、成功ゲートを s_ego+ahead に置く（09-11）。
座標変換は台帳の式（u = 43502.87 − Y, v = X − 89638.36）。yaw は AWSIM が無視するが線の向きを書いておく。
使い方: python3 pass_micro_scenario.py --s 92 --ahead 80 --timeout 60 > /aichallenge/stuck_scen/pm.yaml
"""
import argparse, math, os, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")
l = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1); S, X, Y, PSI = l[:, 0], l[:, 1], l[:, 2], l[:, 3]; TOT = float(S[-1])
ap = argparse.ArgumentParser(); ap.add_argument("--s", type=float, required=True); ap.add_argument("--ahead", type=float, default=80.0)
ap.add_argument("--timeout", type=int, default=60)
# ★09-12 yaw 試験（§120.4）: 線からの横ずれ[m]（左＋）と、yaw を負側へ巻く（θ→θ−360）
ap.add_argument("--lat", type=float, default=0.0); ap.add_argument("--yaw-wrap", action="store_true"); a = ap.parse_args()
def at(s): s %= TOT; return float(np.interp(s, S, X)), float(np.interp(s, S, Y)), float(np.interp(s, S, PSI))
def aw(x, y): return 43502.87 - y, x - 89638.36
x, y, psi = at(a.s); x -= a.lat * math.sin(psi); y += a.lat * math.cos(psi); u, v = aw(x, y)
gx, gy, gpsi = at(a.s + a.ahead); tx, ty = math.cos(gpsi), math.sin(gpsi); nx, ny = -ty, tx
quad = [aw(gx + tx * sx * 1.0 + nx * sy * 3.0, gy + ty * sx * 1.0 + ny * sy * 3.0) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
print("schemaVersion: 2\nname: pm\n\nfail:\n  timeoutSeconds: %d\n\nsuccess:\n  pass:\n    at:" % a.timeout)
for q in quad: print(f"    - [{q[0]:.4f}, {q[1]:.4f}]")
yaw_deg = -math.degrees(psi)
if a.yaw_wrap and yaw_deg > 0: yaw_deg -= 360.0
print(f'\nvehicles:\n  "1":\n    at: [{u:.4f}, {v:.4f}]\n    yaw: {yaw_deg:.4f}\n\nobjects: {{}}')
