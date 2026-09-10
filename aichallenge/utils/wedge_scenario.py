"""楔の姿勢から始めるシナリオを生成する（M2 の土俵・2026-09-10 §102.26）。

【なぜ要るか】M2（壁型のときだけ後退の舵を戻す）の効果を見るには**壁型の脱出が 166 件/腕**要る
（雑音床 sd 7.6 秒・効果 20% の逆算）。`duel4` は 1 台 0.3 件/レースしか出さないので払えない。
**楔の姿勢に直接置いて脱出だけを繰り返す**なら 1 試行 20-40 秒で払える。

【姿勢は実データから取る】`wedge_poses.json` は今日の 95 レースのログから抜いた
**実際に車が陥った壁型 62 姿勢**（隅の壁 < 0.5 m・速度 < 0.3 m/s のエピソード初回）。
合成の姿勢だと「実際には起きない楔」を直してしまうので、実測の姿勢だけを使う。

【座標系】AWSIM のシナリオはローカル座標。地図座標との対応を実データ 3 点で解いた（誤差 0.01 m）:

    awsim_x = -(map_y - 43127.81) + 375.06
    awsim_y =  (map_x - 89631.42) -   6.94        ＝ 地図を +90 度 回した関係

    yaw_scn = -yaw_map[deg]

★台帳（`docs/analysis_20260828_T5_vs_rivals.md:637`）に記録済みの式と、実データからの再導出が
  **完全一致**したので較正は不要。既存のシナリオ 68 本（`aichallenge/stuck_scen/`）も同じ式で作られている。

使い方:
    python3 wedge_scenario.py --list                     # 姿勢の一覧
    python3 wedge_scenario.py --calib > /tmp/calib.yaml  # yaw 較正用（既知の yaw を 4 つ置く）
    python3 wedge_scenario.py --index 0 --yaw-mode A > /tmp/w0.yaml
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ENV = os.path.join(HERE, "../workspace/src/aichallenge_submit/multi_purpose_mpc_ros/env/final_ver3/")

# 地図 → AWSIM ローカル（位置）。実データ 3 点で厳密に解けた。
_MX, _MY = 89631.42, 43127.81      # 地図側の基準（d1 のグリッド）
_AX, _AY = 375.06, -6.94           # AWSIM 側の同じ点


def to_awsim_xy(mx, my):
    return (-(my - _MY) + _AX, (mx - _MX) + _AY)


def to_awsim_yaw(map_yaw_rad, mode="A"):
    """awsim_yaw[deg] = **-map_yaw[deg]**（`docs/analysis_20260828_T5_vs_rivals.md:637`）。

    ★この式は台帳に記録されていたものと、今日 実データ 3 点から独立に導いた式が**完全一致**した:
        台帳   u = 43502.87 - Y   /  v = X - 89638.36   /  yaw = -yaw_map
        再導出 u = -(Y - 43127.81) + 375.06 = -Y + 43502.87   ✅ 同じ
               v =  (X - 89631.42) -   6.94 =  X - 89638.36   ✅ 同じ
    ⚠️ 一時 5.36 度のずれに見えたのは、比較に使った 4 台レースのグリッドが
       `official.yaml`（3 台）と別物だったため。**較正走行は要らない。**
    `mode` は互換のため残すが無視する。
    """
    v = -math.degrees(map_yaw_rad)
    return ((v + 180.0) % 360.0) - 180.0


_line = np.loadtxt(ENV + "traj_mincurv_t48.csv", delimiter=",", skiprows=1)
_S, _LX, _LY = _line[:, 0], _line[:, 1], _line[:, 2]


def gate_ahead(mx, my, ahead_m=12.0, half=2.5):
    """楔の位置から参照線に沿って `ahead_m` 先に、成功判定の四角を置く。

    ⚠️ これが無いと毎試行がタイムアウト（60 秒）まで走り、166×2 試行で 5.5 時間かかる。
    脱出できたら即終了させることで 1 試行 20-40 秒に縮む。
    """
    i = int(np.argmin((_LX - mx) ** 2 + (_LY - my) ** 2))
    j = (i + int(ahead_m / max(np.mean(np.diff(_S)), 1e-6))) % len(_S)
    cx, cy = _LX[j], _LY[j]
    # 進行方向（線の接線）と、その法線
    k = (j + 1) % len(_S)
    tx, ty = _LX[k] - cx, _LY[k] - cy
    n = math.hypot(tx, ty) or 1.0
    tx, ty = tx / n, ty / n
    nx, ny = -ty, tx
    quad = []
    for sx, sy in ((-0.5, -1), (0.5, -1), (0.5, 1), (-0.5, 1)):
        px = cx + tx * sx * 2.0 + nx * sy * half
        py = cy + ty * sx * 2.0 + ny * sy * half
        quad.append([round(v, 4) for v in to_awsim_xy(px, py)])
    return quad


def emit(pose, idx, yaw_mode, timeout):
    ax, ay = to_awsim_xy(pose["x"], pose["y"])
    ayaw = to_awsim_yaw(pose["yaw"], yaw_mode)
    quad = gate_ahead(pose["x"], pose["y"])
    L = [
        "schemaVersion: 2",
        f"name: wedge{idx}",
        "",
        "fail:",
        f"  timeoutSeconds: {timeout}",
        "",
        "success:",
        "  pass:",
        "    at:",
    ]
    L += [f"    - [{q[0]}, {q[1]}]" for q in quad]
    L += ["", "vehicles:", '  "1":',
          f"    at: [{ax:.4f}, {ay:.4f}]", f"    yaw: {ayaw:.4f}", "", "objects: {}", ""]
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=0)
    ap.add_argument("--yaw-mode", default="A", choices=("A", "B"))
    ap.add_argument("--timeout", type=int, default=60)
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--calib", action="store_true")
    a = ap.parse_args()
    poses = json.load(open(os.path.join(HERE, "wedge_poses.json")))
    if a.list:
        for i, p in enumerate(poses):
            ax, ay = to_awsim_xy(p["x"], p["y"])
            print(f"{i:3d} 地図({p['x']:.1f},{p['y']:.1f}) yaw={p['yaw']:+.2f}rad "
                  f"壁{p['wall']:.2f}m → awsim({ax:.1f},{ay:.1f})")
        return
    if a.calib:
        # ★yaw 較正: 既知の 4 つの yaw を置いて 1 本走らせ、ログの map yaw と突き合わせる。
        base = poses[0]
        ax, ay = to_awsim_xy(base["x"], base["y"])
        L = ["schemaVersion: 2", "name: yawcalib", "", "fail:", "  timeoutSeconds: 30", "",
             "vehicles:"]
        for k, yaw in enumerate((0.0, 45.0, 90.0, 135.0), start=1):
            L += [f'  "{k}":', f"    at: [{ax + (k - 1) * 6.0:.4f}, {ay:.4f}]",
                  f"    yaw: {yaw:.4f}"]
        L += ["", "objects: {}", ""]
        print("\n".join(L))
        return
    if not (0 <= a.index < len(poses)):
        sys.exit(f"index は 0..{len(poses)-1}")
    print(emit(poses[a.index], a.index, a.yaw_mode, a.timeout))


if __name__ == "__main__":
    main()
