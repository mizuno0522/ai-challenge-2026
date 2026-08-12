#!/usr/bin/env python3
"""ある瞬間の K本のロールアウトを「何をした案か」で分類し、コスト内訳を出す。

[[mppi_w_obs_was_an_order_too_small]] で w_obs=800 の誤りを見つけたのと同じ方法。
あのときは「すり抜け vs 回避」で分類した。ここは症状が逆
（[[mppi_costs_progress_for_offset]]: 横には出るが前へ進まない）なので

    追い越し案 … 横 >= pass_clearance を確保して、相手より前へ出る
    減速案     … 横へ出ずに速度を落として相手に追いつかない
    直進案     … 横へ出ず速度も落とさない（＝ぶつかる）

の3群に分けて、どの項が「減速案」を安くしているかを見る。

使い方:
    python3 mppi_cost_decomp.py                    # 既定
    python3 mppi_cost_decomp.py --w-obs 3000 --w-prog 100
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np

_PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_PKG))
from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig, _wrap_to_pi  # noqa: E402
from mppi_overtake_iso import load_ref, Rival                             # noqa: E402


def terms(mppi, X, Y, PSI, V, u, obstacles, lateral_offset, speed_cap, dt):
    """_cost と同じ式を項ごとに返す。式を変えたらここも直すこと。"""
    cfg, ref = mppi.cfg, mppi.ref
    K, N = X.shape
    wp = ref.grid.query(X.ravel(), Y.ravel())
    rx = ref.x[wp].reshape(K, N); ry = ref.y[wp].reshape(K, N)
    rpsi = ref.psi[wp].reshape(K, N)
    rub = ref.ub[wp].reshape(K, N); rlb = ref.lb[wp].reshape(K, N)
    rs = ref.s[wp].reshape(K, N)

    dx = X - rx; dy = Y - ry
    cte = np.cos(rpsi) * dy - np.sin(rpsi) * dx
    head = _wrap_to_pi(PSI - rpsi)

    out = {}
    out["cte"] = cfg.w_cte * np.sum((cte - lateral_offset) ** 2, axis=1)
    out["head"] = cfg.w_head * np.sum(head ** 2, axis=1)

    v_tgt = np.minimum(mppi.v_target_ref[wp].reshape(K, N), speed_cap)
    out["speed"] = cfg.w_speed * np.sum((V - v_tgt) ** 2, axis=1)

    ds = rs[:, -1] - rs[:, 0]
    total_s = float(ref.s[-1] + (ref.s[1] - ref.s[0]))
    ds = np.where(ds < -total_s / 2.0, ds + total_s, ds)
    out["prog"] = -cfg.w_prog * ds

    ub_eff = np.maximum(rub - cfg.track_bound_clearance, cfg.bound_floor)
    lb_eff = np.minimum(rlb + cfg.track_bound_clearance, -cfg.bound_floor)
    over = np.maximum(0.0, cte - ub_eff) + np.maximum(0.0, lb_eff - cte)
    out["bound"] = cfg.w_bound * np.sum(over ** 2, axis=1)

    room_l = np.maximum(0.0, ub_eff - cte)
    room_r = np.maximum(0.0, cte - lb_eff)
    near = (np.maximum(0.0, cfg.wall_influence - room_l) ** 2 +
            np.maximum(0.0, cfg.wall_influence - room_r) ** 2)
    out["wall"] = cfg.w_wall * np.sum(near, axis=1)

    obs = np.zeros(K)
    if obstacles:
        t = (np.arange(N) + 1) * dt
        for ox, oy, ovx, ovy in obstacles:
            lat_scale = cfg.obs_pred_lat_tau * (1.0 - np.exp(-t / cfg.obs_pred_lat_tau))
            px = ox + ovx * t; py = oy + ovy * lat_scale
            ddx = X - px[None, :]; ddy = Y - py[None, :]
            c, s_ = np.cos(rpsi), np.sin(rpsi)
            lon = c * ddx + s_ * ddy
            lat = -s_ * ddx + c * ddy
            d = np.sqrt((lon / cfg.r_safe_lon) ** 2 + (lat / cfg.r_safe_lat) ** 2)
            obs += cfg.w_obs * np.sum(np.maximum(0.0, 1.0 - d) ** 2, axis=1)
    out["obs"] = obs

    dsteer = np.diff(u[:, :, 0], axis=1, prepend=u[:, :1, 0])
    out["dsteer"] = cfg.w_dsteer * np.sum(dsteer ** 2, axis=1)
    out["steer"] = cfg.w_steer * np.sum(u[:, :, 0] ** 2, axis=1)
    out["term"] = cfg.w_terminal * (cfg.w_cte * (cte[:, -1] - lateral_offset) ** 2
                                    + cfg.w_head * head[:, -1] ** 2)
    return out, cte, V


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--w-obs", type=float, default=None)
    ap.add_argument("--w-prog", type=float, default=None)
    ap.add_argument("--gap", type=float, default=8.0)
    ap.add_argument("--v-rival", type=float, default=4.5)
    ap.add_argument("--rival-lat", type=float, default=0.8)
    ap.add_argument("--v-ego", type=float, default=6.5)
    ap.add_argument("--offset", type=float, default=-1.7,
                    help="戦術層が出しているのと同じ横シフト指令[m]")
    ap.add_argument("--start-wp", type=int, default=40)
    args = ap.parse_args()

    over = {}
    if args.w_obs is not None:
        over["w_obs"] = args.w_obs
    if args.w_prog is not None:
        over["w_prog"] = args.w_prog
    cfg = MPPIConfig(seed=0, **over)
    ref = load_ref(3.0)
    mppi = MPPI(cfg, ref)

    i0 = args.start_wp
    state = np.array([float(ref.x[i0]), float(ref.y[i0]),
                      float(ref.psi[i0]), args.v_ego])
    rival = Rival(ref, float(ref.s[i0]) + args.gap, args.v_rival, args.rival_lat)
    obstacles = [rival.state()]

    u = mppi._sample()
    X, Y, PSI, V = mppi._rollout(state, u)
    out, cte, Vr = terms(mppi, X, Y, PSI, V, u, obstacles,
                         args.offset, float("inf"), cfg.rollout_dt)
    total = sum(out.values())

    # 分類。相手の車体フレームでの終端の縦位置で「前へ出たか」を見る
    rx, ry, rvx, rvy = obstacles[0]
    rn = math.hypot(rvx, rvy)
    c, s_ = (rvx / rn, rvy / rn) if rn > 1e-6 else (math.cos(ref.psi[i0]),
                                                   math.sin(ref.psi[i0]))
    t_end = cfg.horizon * cfg.rollout_dt
    r_end_x = rx + rvx * t_end; r_end_y = ry + rvy * t_end
    lon_end = c * (X[:, -1] - r_end_x) + s_ * (Y[:, -1] - r_end_y)   # +なら自車が前
    lat_max = np.max(np.abs(cte), axis=1)
    v_end = Vr[:, -1]

    passing = (lat_max >= 1.7) & (lon_end > -1.0)
    braking = (~passing) & (v_end < args.v_rival)
    through = ~passing & ~braking

    print(f"設定: w_obs={cfg.w_obs:.0f} w_prog={cfg.w_prog:.0f} "
          f"w_speed={cfg.w_speed:.0f} | 相手 {args.gap:.0f}m先 "
          f"{args.v_rival:.1f}m/s 横{args.rival_lat:+.1f}m / 自車 {args.v_ego:.1f}m/s "
          f"指令オフセット {args.offset:+.1f}m")
    print(f"本数: 追い越し {passing.sum()} / 減速 {braking.sum()} / "
          f"直進 {through.sum()}  (K={cfg.num_samples})\n")

    keys = ["cte", "head", "speed", "prog", "bound", "wall", "obs",
            "dsteer", "steer", "term"]
    print(f"{'群':10s} {'本数':>4s} {'最小総コスト':>10s} " +
          " ".join(f"{k:>8s}" for k in keys))
    for label, m in (("追い越し", passing), ("減速", braking), ("直進", through)):
        if not m.any():
            print(f"{label:10s} {0:4d}  （該当なし）")
            continue
        j = np.argmin(np.where(m, total, np.inf))   # 群内の最小コスト解
        print(f"{label:10s} {m.sum():4d} {total[j]:10.0f} " +
              " ".join(f"{out[k][j]:8.0f}" for k in keys))

    best = int(np.argmin(total))
    which = ("追い越し" if passing[best] else "減速" if braking[best] else "直進")
    print(f"\n最小コスト解は【{which}】 総 {total[best]:.0f} "
          f"(横max {lat_max[best]:.2f}m 終端v {v_end[best]:.2f}m/s)")


if __name__ == "__main__":
    main()
