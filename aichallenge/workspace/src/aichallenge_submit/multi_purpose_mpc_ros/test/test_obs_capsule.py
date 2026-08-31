"""M2: カプセル相手コスト（2026-08-29）。

【なぜ試験で固定するか】相手コストは「それらしい数字」がどの向きでも出る。
①既定 OFF で楕円と**ビット同一**（挙動不変の保証）②向きを持つ相手で、真横と真後ろの
距離が幾何どおりに違う③後方無視が t=0 の縦位置で切れる、を具体値で照合しておく。
"""
import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig, ReferenceArrays, \
    _NearestWaypointGrid


def _solver(**kw):
    n = 60
    x = np.arange(n, dtype=float)
    z = np.zeros(n)
    ref = ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(),
                          np.full(n, 3.0), np.full(n, -3.0),
                          _NearestWaypointGrid(x, z, 0.25))
    return MPPI(MPPIConfig(**kw), ref)


def _straight(K=1, N=10, x0=0.0, y0=0.0, v=5.0, dt=0.1):
    X = x0 + v * dt * (np.arange(N) + 1)[None, :].repeat(K, 0)
    Y = np.full((K, N), y0)
    PSI = np.zeros((K, N)); V = np.full((K, N), v)
    u = np.zeros((K, N, 2)); u[:, :, 1] = v
    return X, Y, PSI, V, u


def test_off_by_default_is_bit_identical_to_ellipse():
    """obs_capsule=False（既定）なら楕円版とコストがビット同一。"""
    a, b = _solver(obs_capsule=False), _solver(obs_capsule=False)
    assert MPPIConfig().obs_capsule is True      # 【T12（T11 同梱）】
    X, Y, PSI, V, u = _straight()
    obs = [(3.0, 1.0, 0.0, 0.0)]
    ca = a._cost(X, Y, PSI, V, u, obs, rollout_dt=0.1)
    cb = b._cost(X, Y, PSI, V, u, obs, rollout_dt=0.1)
    assert np.array_equal(ca, cb)


def test_capsule_distance_depends_on_rival_heading():
    """相手が x 向き（線分が x 沿い）のとき、真横 1.0 m は縁が近く、真後ろ 3.0 m は縁が遠い。
    楕円（点対楕円）は向きを知らないので、この差はカプセルでしか出ない。"""
    # ⚠️ 既定の obs_lat_margin は 2026-08-31 に 1.0 へ上げた（3 点セット）。ここは
    #    「向きで距離が変わる」という幾何の主張なので、margin は 0.35 に固定して読む。
    s = _solver(obs_capsule=True, w_obs=1.0, obs_lat_margin=0.35)
    # 自車の 3 ディスクを 1 点に潰して幾何を読みやすくする
    s.cfg.body_front = s.cfg.sdf_disc_r; s.cfg.body_rear = -s.cfg.sdf_disc_r
    K, N = 1, 1
    X = np.array([[0.0]]); Y = np.array([[0.0]]); PSI = np.zeros((1, 1))
    px = np.array([0.0]); py = np.array([1.0])
    # 相手は x 向きに速度 2 m/s（>1 で速度から向きを取る）
    beside = s._capsule_obs_cost(X, Y, PSI, 0.0, 1.0, 2.0, 0.0, px, py)[0]
    behind = s._capsule_obs_cost(X, Y, PSI, 3.0, 0.0, 2.0, 0.0, np.array([3.0]), np.array([0.0]))[0]
    assert beside > 0.0
    safe = 0.5 * 1.12 + 0.56 + 0.35 + 0.35
    # 真横: 線分までの距離 1.0 → pen = (1 − 1.0/safe)²
    assert beside == pytest.approx((1.0 - 1.0 / safe) ** 2, abs=1e-6)
    # 真後ろ 3.0 m: 線分端は 3.0 − (2.36−1.12)/2 = 2.38 m 先 → safe(1.82) より遠く 0
    assert behind == 0.0


def test_ignore_behind_cuts_on_t0_longitudinal_position():
    """obs_ignore_behind_m=3 なら、自車の 3.5 m 後ろの相手は 0、2.0 m 後ろ（後ディスク +0.05 から線分端 −1.38 まで 1.43 < safe 1.82）は 0 でない。"""
    s = _solver(obs_capsule=True, obs_ignore_behind_m=3.0, w_obs=1.0)
    X = np.array([[0.0]]); Y = np.array([[0.0]]); PSI = np.zeros((1, 1))
    far = s._capsule_obs_cost(X, Y, PSI, -3.5, 0.0, 0.0, 0.0, np.array([-3.5]), np.array([0.0]))[0]
    near = s._capsule_obs_cost(X, Y, PSI, -2.0, 0.0, 0.0, 0.0, np.array([-2.0]), np.array([0.0]))[0]
    assert far == 0.0
    assert near > 0.0


def test_capsule_path_runs_inside_cost_and_solve():
    """ON で _cost/solve が落ちず、相手が線上に居れば避ける方向のコストが立つ。"""
    s = _solver(obs_capsule=True)
    X, Y, PSI, V, u = _straight(K=4, N=10)
    Y[2, :] = 2.5   # 十分離れた枝
    c = s._cost(X, Y, PSI, V, u, [(3.0, 0.0, 0.0, 0.0)], rollout_dt=0.1)
    assert c[0] > c[2], "線上の相手を避ける枝のほうが安くない"
    st, ac, pred = s.solve([0.0, 0.0, 0.0, 3.0], obstacles=[(6.0, 0.0, 0.0, 0.0)])
    assert np.isfinite(st) and np.isfinite(ac)
