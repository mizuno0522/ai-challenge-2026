#!/usr/bin/env python3
"""MPPI をシミュレータ抜きで閉ループ評価する（isolated test）。

なぜ要るのか
------------
2026-08-01〜02 の最大の障害は「測定ノイズが効果量より大きい」ことだった。
`make overtake-ab` は1本8分かかり、**同じ設定を繰り返しても** ペナルティが
3/3/9 と 7/10/10 の間で動く（1時間半の差で）。この分散の主因は相手車との
遭遇の仕方で、指標を変えても消えない。

1位チームのログのコメントには `isolated --rate-test` / `isolated --track` という
単体試験への言及があり、「raw ジッタ 0.040→0.020」のような細かい数値を出している。
**シミュレータを回さずに MPPI 単体を振れる環境**を持っているということで、
それが彼らの探索速度の源だと思われる。同じものを用意する。

ここでは AWSIM の代わりに MPPI 自身と同じ運動学自転車モデルで車を進める。
絶対値の再現性は無い（AWSIM の物理・遅れ・ノイズが無い）が、
**同じ条件で設定だけを振ったときの優劣**は数秒で判定できる。

使い方:
    python3 mppi_isolated.py                      # 既定と LP-MPPI を比較
    python3 mppi_isolated.py --sweep lp_cutoff_hz 1.5 2.5 3.5 5.0
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np

_PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_PKG))
from multi_purpose_mpc_ros.core.mppi import (            # noqa: E402
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)

# 【opt2 -> t48・2026-08-20】ここは長らく **走っていない線**を参照していた。
# 実機の走行線は traj_mincurv_t48（config.yaml が読む線）で、opt2 とは最大0.60mずれる
# （[[corridor_measured_along_wrong_line]]）。走路境界も定数 2.2m だったので、
# harness は「幅が一定の、走らない線」の上で設定を比べていたことになる。
CSV = _PKG / "env/final_ver3/traj_mincurv_t48.csv"
CORRIDOR = _PKG / "env/final_ver3/corridor_t48.csv"

# corridor_t48.csv の ub/lb は「壁までの距離」ではない。make_corridor.py の規約は
#     ub = (真の余裕が WALL_CLEARANCE_FLOOR=1.20m を割るまで車体中心が寄れる量)
#          + BT_CORRIDOR_MARGIN(1.30)
# で、bt_navigator が 1.30 を引いて使う。MPPI に渡すときも 1.30 を引いて
# 「使えるシフト量」に戻し、車体余裕は既に 1.20 が入っているので
# track_bound_clearance は 0.0 にすること（二重に引かない）。
BT_CORRIDOR_MARGIN = 1.30


def load_ref(half_width: float = 0.0) -> ReferenceArrays:
    """走行線 t48 と、その線で測り直したコリドーを読む。

    half_width>0 を渡すと旧来の定数境界に戻る（既定 0 = 実測コリドー）。
    """
    # 列: s_m, x_m, y_m, psi_rad, kappa_radpm, vx_mps, ax_mps2
    raw = np.loadtxt(CSV, delimiter=",", skiprows=1)
    s, x, y, psi, kappa = raw[:, 0], raw[:, 1], raw[:, 2], raw[:, 3], raw[:, 4]
    if half_width > 0.0:
        ub = np.full_like(x, half_width)
        lb = np.full_like(x, -half_width)
    else:
        cor = np.loadtxt(CORRIDOR, delimiter=",", skiprows=1)
        if len(cor) != len(x) or np.max(np.abs(cor[:, 0] - x)) > 1e-3:
            raise SystemExit(
                "corridor_t48.csv が走行線と一致しません（再生成が必要）: "
                f"行数 {len(cor)} vs {len(x)}")
        ub = cor[:, 2] - BT_CORRIDOR_MARGIN
        lb = cor[:, 3] + BT_CORRIDOR_MARGIN
    return ReferenceArrays(x, y, psi, kappa, s, ub, lb,
                           _NearestWaypointGrid(x, y, 0.25))


# 実車の較正値（実ログ3本・R²0.99）。[[steer_wire_to_tire_is_half]]
WIRE_GAIN = 1.639        # 内部δ -> ワイヤ（mppi_controller が掛ける値）
REALIZE_RATIO = 0.515    # ワイヤ -> 実現タイヤ角
STEER_TAU = 0.25         # [s]


def run(ref: ReferenceArrays, cfg: MPPIConfig, steps: int = 1200,
        dt: float = 0.033, obstacles=None):
    """閉ループで回し、追従品質を返す。

    dt は制御周期（既定 30Hz）。MPPI 内部の rollout_dt とは別物。
    """
    mppi = MPPI(cfg, ref)
    i0 = 10
    state = np.array([ref.x[i0], ref.y[i0], ref.psi[i0], 6.0])
    ctes, heads, steers, vs, solve_ms = [], [], [], [], []
    d_real = 0.0          # 実現タイヤ角[rad]。run ごとに 0 から始める
    for _ in range(steps):
        t0 = time.perf_counter()
        steer, accel, _ = mppi.solve(state, obstacles, steer0=d_real)
        solve_ms.append(1e3 * (time.perf_counter() - t0))
        # 【プラントにアクチュエータを入れる・2026-08-20】ここは長らく core が返した
        # steer をそのままタイヤ角として積分していた＝**ゲイン往復も遅れも無い世界**。
        # そのせいで「ノードが steer/gain を publish していた（実現率0.314倍）」欠陥が
        # 単体試験に一度も現れなかった。実測は 実現タイヤ角 = 0.515*ワイヤ(t-0.25s) で、
        # ワイヤ = steer*gain なので、内部δに対する実現率は 0.515*1.639 = 0.845。
        d_target = REALIZE_RATIO * (steer * WIRE_GAIN)
        d_real = (d_target if STEER_TAU <= 0.0
                  else d_real + (d_target - d_real) * min(1.0, dt / STEER_TAU))
        # 運動学自転車で1ステップ進める
        v = max(0.0, state[3] + accel * dt)
        psi = state[2] + v * np.tan(d_real) / cfg.length * dt
        state = np.array([state[0] + v * np.cos(psi) * dt,
                          state[1] + v * np.sin(psi) * dt, psi, v])
        wp = int(ref.grid.query(np.array([state[0]]), np.array([state[1]]))[0])
        dx, dy = state[0] - ref.x[wp], state[1] - ref.y[wp]
        ctes.append(np.cos(ref.psi[wp]) * dy - np.sin(ref.psi[wp]) * dx)
        heads.append((state[2] - ref.psi[wp] + np.pi) % (2 * np.pi) - np.pi)
        steers.append(steer); vs.append(v)
    c = np.abs(np.array(ctes)); h = np.abs(np.array(heads))
    st = np.array(steers)
    return dict(
        cte_p50=float(np.median(c)), cte_p95=float(np.percentile(c, 95)),
        cte_max=float(c.max()), head_p95=float(np.percentile(h, 95)),
        # 操舵のジッタ＝1階差分のRMS。1位が "raw ジッタ" と呼んでいる指標に相当。
        jitter=float(np.sqrt(np.mean(np.diff(st) ** 2))),
        v_mean=float(np.mean(vs)), solve_ms=float(np.median(solve_ms)),
        lost=bool(c.max() > 5.0),     # 5m 外れたら破綻扱い
    )


def show(label, r):
    flag = "  [破綻]" if r["lost"] else ""
    print(f"{label:28s} cte p50 {r['cte_p50']:5.2f} p95 {r['cte_p95']:5.2f} "
          f"max {r['cte_max']:5.2f}  head p95 {r['head_p95']:5.3f}  "
          f"ジッタ {r['jitter']:.4f}  平均 {r['v_mean']:4.1f}m/s  "
          f"{r['solve_ms']:4.1f}ms{flag}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=1200)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--sweep", nargs="+", default=None,
                    help="<param> <値...> の形で1つのパラメータを振る")
    ap.add_argument("--obstacles", action="store_true", help="他車を2台置く")
    args = ap.parse_args()

    ref = load_ref()
    obs = None
    if args.obstacles:
        obs = [(ref.x[60], ref.y[60], 2.0, 0.0), (ref.x[90], ref.y[90], 2.0, 0.0)]

    # 【harness の既定を実機に合わせる・2026-08-20】
    #  ・プランナ側にもアクチュエータを教える（steer_realize_gain / steer_tau）。
    #    プラントだけ較正してプランナが即応を前提にしていると、harness は
    #    「モデル誤差だけを見る試験」になり、設定の優劣が測れない。
    #  ・track_bound_clearance=0.0: corridor_t48 の ub は既に「車体中心が真の余裕
    #    1.20m を割るまで寄れる量」なので、ここで半幅を二重に引かない。
    base_kw = dict(steer_realize_gain=REALIZE_RATIO * WIRE_GAIN,
                   steer_tau=STEER_TAU,
                   track_bound_clearance=0.0)

    def bench(label, **kw):
        rs = []
        for sd in range(args.seeds):
            cfg = MPPIConfig(seed=sd, **{**base_kw, **kw})
            rs.append(run(ref, cfg, steps=args.steps, obstacles=obs))
        # seed 間の中央値を取る（1回の結果に引きずられないように）
        agg = {k: (float(np.median([r[k] for r in rs])) if not isinstance(rs[0][k], bool)
                   else any(r[k] for r in rs)) for k in rs[0]}
        show(label, agg)
        return agg

    if args.sweep:
        name, vals = args.sweep[0], [float(v) for v in args.sweep[1:]]
        bench("基準（LPなし）")
        for v in vals:
            bench(f"{name}={v}", **{name: v})
    else:
        bench("基準（ノット8・LPなし）")
        bench("LP 2.5Hz", lp_cutoff_hz=2.5)
        bench("LP 2.5Hz・ノット無効", lp_cutoff_hz=2.5, steer_knots=0)
        bench("LP 2.5Hz・後段平滑も無効", lp_cutoff_hz=2.5, smooth_window=0)


if __name__ == "__main__":
    main()
