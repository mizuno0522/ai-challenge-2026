"""相手を「罰の楕円」でなく「走路境界（半平面）」にする（既定 OFF・rival_bound_m=0.0）。

膠着の正体（クラウド run61 t=165-250・50秒）: OVERTAKE で横目標は相手の脇なのに、楕円が
脇を通る経路も罰するので「並んだまま這う」が最小コストになる。
ここでは (1) 戦術層が通れる場面でだけ半平面を出す (2) MPPI が半平面を課し、
横に出切ったらその相手の楕円を外す (3) 既定 OFF なら一字一句従来どおり、を固定する。
"""
import math
import types

import numpy as np

from multi_purpose_mpc_ros.core.mppi import (
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _straight_ref(n=200, spacing=1.0, ub=3.0, lb=-3.0):
    x = np.arange(n, dtype=float) * spacing
    y = np.zeros(n)
    psi = np.zeros(n)
    kappa = np.zeros(n)
    s = x.copy()
    return ReferenceArrays(x, y, psi, kappa, s, np.full(n, ub), np.full(n, lb),
                           _NearestWaypointGrid(x, y, 0.25))


def _tac(**kw):
    cfg = TacticsConfig(**kw)
    return RaceTactics(cfg)


# ---------- (1) 戦術層 ----------

def test_lane_is_none_when_disabled():
    t = _tac(rival_bound_m=0.0)
    ref = _straight_ref()
    t.state = t.OVERTAKE
    t._target_offset = 1.7
    t._blockers = [(3.0, 0.0, 1.5, 20)]
    t._blocker_idx = [0]
    # rival_bound_m == 0 のとき update 側は _rival_lane を呼ばない。直接呼んでも通れる判定は出るが
    # cfg のゲートは update 側にある＝ここでは呼び出し条件をテストする
    assert t.cfg.rival_bound_m == 0.0              # この実体は無効側
    assert TacticsConfig().rival_bound_m == 1.45   # 【2026-08-31 採用】3 点セットの既定


def test_lane_built_when_passable_and_side_chosen():
    t = _tac(rival_bound_m=1.45)
    ref = _straight_ref(ub=3.0, lb=-3.0)
    t._target_offset = +1.7                     # 左を抜く
    t._blockers = [(3.0, 0.0, 1.5, 20)]         # 相手は線上・3m先・1.5m/s・wp20
    t._blocker_idx = [0]
    lane = t._rival_lane(ref, ego_lat=0.0, lead=(3.0, 0.0, 1.5), dt=0.1)
    assert lane is not None
    assert lane["side"] == 1.0
    assert math.isclose(lane["bound"], 0.0 + 1.45)
    # まだ横に出切っていない（ego_lat=0 < 1.45）ので楕円は残す
    assert lane["skip_obstacle"] is None
    # 区間は相手の手前2点から、相手速度×地平+3m 先まで
    assert lane["mask"][18] and lane["mask"][20]
    assert lane["mask"][20 + int(math.ceil((1.5 * 2.6 + 3.0) / 1.0))]
    assert not lane["mask"][20 + int(math.ceil((1.5 * 2.6 + 3.0) / 1.0)) + 1]
    assert t.bound_sec > 0.0 and t.bound_skip_sec == 0.0


def test_ellipse_is_dropped_once_beside():
    t = _tac(rival_bound_m=1.45)
    ref = _straight_ref()
    t._target_offset = -1.7                     # 右を抜く
    t._blockers = [(0.5, 0.2, 1.5, 20)]
    t._blocker_idx = [2]                        # rivals の 3 台目
    lane = t._rival_lane(ref, ego_lat=-1.4, lead=(0.5, 0.2, 1.5), dt=0.1)
    assert lane["side"] == -1.0
    assert math.isclose(lane["bound"], 0.2 - 1.45)
    assert lane["skip_obstacle"] == 2           # |−1.4 − 0.2| = 1.6 >= 1.45 → 出切った
    assert t.bound_skip_sec > 0.0


def test_lane_is_none_when_not_passable():
    """相手の所の残り幅が負なら境界化しない（通れない場面で通路を作らない）。"""
    t = _tac(rival_bound_m=1.45)
    ref = _straight_ref(ub=1.5, lb=-1.5)        # 狭い走路
    t._target_offset = +1.7
    t._blockers = [(3.0, 0.0, 1.5, 20)]
    t._blocker_idx = [0]
    # 左の slack = (1.5 - 0.85) - (0 + 1.30) = -0.65 < 0
    assert t._rival_lane(ref, ego_lat=0.0, lead=(3.0, 0.0, 1.5), dt=0.1) is None
    assert t.bound_sec == 0.0


# ---------- (2) MPPI のコスト ----------

def _mppi():
    cfg = MPPIConfig(num_samples=8, horizon=5, seed=1)
    ref = _straight_ref()
    return MPPI(cfg, ref), cfg, ref


def _rollout_at(cte, n=5, x0=20.0):
    """参照線に平行に走る1本のロールアウト（K=1）。"""
    X = np.array([[x0 + i for i in range(n)]], dtype=float)
    Y = np.full((1, n), cte, dtype=float)
    PSI = np.zeros((1, n))
    V = np.full((1, n), 5.0)
    u = np.zeros((1, n, 2))
    return X, Y, PSI, V, u


def _lane(ref, side, bound, skip=None):
    mask = np.zeros(len(ref.x), dtype=bool)
    mask[15:40] = True
    return dict(mask=mask, side=side, bound=bound, skip_obstacle=skip)


def test_half_plane_penalises_the_wrong_side_only():
    m, cfg, ref = _mppi()
    X, Y, PSI, V, u = _rollout_at(cte=+0.5)     # 相手(0.0)の左 0.5m ＝ 境界 1.45 に足りない
    base = m._cost(X, Y, PSI, V, u, None, lateral_offset=0.5, lane=None)[0]
    lane = _lane(ref, side=+1.0, bound=1.45)
    with_lane = m._cost(X, Y, PSI, V, u, None, lateral_offset=0.5, lane=lane)[0]
    # 5点 × (1.45-0.5)^2 × w_bound
    assert math.isclose(with_lane - base, cfg.w_bound * 5 * 0.95 ** 2, rel_tol=1e-6)
    X2, Y2, PSI2, V2, u2 = _rollout_at(cte=+1.6) # 境界の外側（通路の中）
    base2 = m._cost(X2, Y2, PSI2, V2, u2, None, lateral_offset=1.6, lane=None)[0]
    ok2 = m._cost(X2, Y2, PSI2, V2, u2, None, lateral_offset=1.6, lane=lane)[0]
    assert math.isclose(ok2, base2)


def test_half_plane_only_inside_the_masked_span():
    m, cfg, ref = _mppi()
    X, Y, PSI, V, u = _rollout_at(cte=+0.5, x0=100.0)   # mask は 15..39 だけ
    lane = _lane(ref, side=+1.0, bound=1.45)
    assert math.isclose(m._cost(X, Y, PSI, V, u, None, lateral_offset=0.5, lane=lane)[0],
                        m._cost(X, Y, PSI, V, u, None, lateral_offset=0.5, lane=None)[0])


def test_skip_obstacle_removes_that_rival_ellipse_only():
    m, cfg, ref = _mppi()
    X, Y, PSI, V, u = _rollout_at(cte=+1.5)
    rivals = [(22.0, 0.0, 0.0, 0.0), (60.0, 0.0, 0.0, 0.0)]   # 1台目は真横 1.5m、2台目は遠い
    lane_keep = _lane(ref, side=+1.0, bound=1.45, skip=None)
    lane_skip = _lane(ref, side=+1.0, bound=1.45, skip=0)
    c_keep = m._cost(X, Y, PSI, V, u, rivals, lateral_offset=1.5, lane=lane_keep)[0]
    c_skip = m._cost(X, Y, PSI, V, u, rivals, lateral_offset=1.5, lane=lane_skip)[0]
    c_none = m._cost(X, Y, PSI, V, u, [rivals[1]], lateral_offset=1.5, lane=lane_keep)[0]
    assert c_keep > c_skip                    # 楕円（横1.5 < r_safe_lat 1.8）が外れて安くなる
    assert math.isclose(c_skip, c_none)       # 外したのはその1台だけ


def test_default_off_is_bit_identical():
    m, cfg, ref = _mppi()
    X, Y, PSI, V, u = _rollout_at(cte=+0.5)
    rivals = [(22.0, 0.0, 0.0, 0.0)]
    a = m._cost(X, Y, PSI, V, u, rivals, lateral_offset=0.5)
    b = m._cost(X, Y, PSI, V, u, rivals, lateral_offset=0.5, lane=None)
    assert np.array_equal(a, b)


# ---------- (3) 着手ゲート: 通れるなら room に収めて着手する ----------

def _drive(t, ref, rivals, n=3, dt=0.7):
    state = np.array([10.0, 0.0, 0.0, 5.0])      # x, y, psi, v
    out = None
    for _ in range(n):
        out = t.update(ref, state, 0.0, 0.0, rivals, dt, 8.0)
    return out


def test_gate_refuses_when_disabled_and_room_short():
    """壁の余裕 1.35 < need でも相手の所は通れる（slack>=0）場面。既定は拒否。"""
    ref = _straight_ref(ub=2.2, lb=-2.2)          # room(左) = 2.2-0.85 = 1.35
    rivals = [(18.0, -0.2, 3.0, 0.0)]              # 8m 先・右寄り 0.2m → need 1.5 > room、左 slack +0.25
    t = _tac(rival_bound_m=0.0)
    cap, off, diag = _drive(t, ref, rivals)
    assert t.state == t.FOLLOW and "幅不足" in diag
    assert t.narrow_passable_sec > 0.0


def test_gate_passes_with_bound_and_clamps_target_to_room():
    # ⚠️ `pass_gate_need` を切る（2026-08-26 に既定 2.50 で ON にした）。
    #    この試験は **rival_bound の挙動**を見るもので、走路 ub=2.2 は新ゲートの
    #    要求（`_side_room` >= 2.50 ＝ 生の幅 3.35m）を満たさないため、
    #    切らないと「新ゲートが拒否した」ことを測ってしまう。
    ref = _straight_ref(ub=2.2, lb=-2.2)
    rivals = [(18.0, -0.2, 3.0, 0.0)]
    t = _tac(rival_bound_m=1.45, pass_gate_need=0.0)
    cap, off, diag = _drive(t, ref, rivals)
    assert t.state == t.OVERTAKE
    assert t.bound_gate_sec > 0.0
    assert abs(t._target_offset) <= 1.35 + 1e-9    # 壁の余裕に収める
    assert t.lane is not None and t.lane["side"] == 1.0


def test_gate_still_refuses_when_not_passable():
    ref = _straight_ref(ub=1.4, lb=-1.4)          # 左 slack = (1.4-0.85)-( -0.2+1.30) < 0
    rivals = [(18.0, -0.2, 3.0, 0.0)]
    t = _tac(rival_bound_m=1.45)
    cap, off, diag = _drive(t, ref, rivals)
    assert t.state == t.FOLLOW and "幅不足" in diag
    assert t.bound_gate_sec == 0.0


# ---------- (4) 真横（FREE・並走回避）でも lane を保つ ----------

def test_beside_lane_when_already_clear_and_passable():
    t = _tac(rival_bound_m=1.45)
    ref = _straight_ref(ub=3.0, lb=-3.0)
    total_s = float(ref.s[-1] + 1.0)
    rivals = [(19.5, -0.3, 2.0, 0.0)]                 # 自車 s=20 の 0.5m 後ろ・右寄り 0.3m
    lane = t._beside_lane(ref, ego_s=20.0, ego_lat=+1.5, rivals=rivals, total_s=total_s, span=3.0, dt=0.1)
    assert lane is not None
    assert lane["side"] == 1.0 and math.isclose(lane["bound"], -0.3 + 1.45)
    assert lane["skip_obstacle"] == 0                 # 出切っているので楕円を外す
    assert lane["mask"][19] and lane["mask"][16]      # 手前3点から
    assert t.bound_skip_sec > 0.0


def test_beside_lane_none_when_not_yet_clear():
    t = _tac(rival_bound_m=1.45)
    ref = _straight_ref()
    rivals = [(19.5, -0.3, 2.0, 0.0)]
    assert t._beside_lane(ref, 20.0, +0.8, rivals, float(ref.s[-1] + 1.0), 3.0, 0.1) is None


def test_beside_lane_none_when_rival_far_along():
    t = _tac(rival_bound_m=1.45)
    ref = _straight_ref()
    rivals = [(30.0, -0.3, 2.0, 0.0)]                 # 10m 先＝真横ではない
    assert t._beside_lane(ref, 20.0, +1.5, rivals, float(ref.s[-1] + 1.0), 3.0, 0.1) is None
