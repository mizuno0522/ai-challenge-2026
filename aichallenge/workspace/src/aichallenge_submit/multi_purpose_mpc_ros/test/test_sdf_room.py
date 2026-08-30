"""T9: SDF を知る幅ゲート（2026-08-29）。

【なぜ】run115（T8）は走路幅では「通れる」左車線が s=215 で SDF に塞がれ、着手→失速→反対側→失速で
20 秒。幅ゲートに壁の形（距離場）を見せる。①既定 0.0 なら従来とビット同一 ②壁が窓の途中で
迫る参照線では、走路幅より小さい幅を返す ③壁が遠ければ走路幅のまま、を固定する。
"""
import numpy as np
import pytest

from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


class _Ref:
    def __init__(self, n=80, ub=3.0, lb=-3.0):
        self.x = np.arange(n, dtype=float); self.y = np.zeros(n); self.psi = np.zeros(n)
        self.s = self.x.copy(); self.ub = np.full(n, ub); self.lb = np.full(n, lb)


def _wall_fn_left_wall_from_x(x_wall_from, wall_y):
    """x ≥ x_wall_from では y=wall_y に壁がある（それより手前は壁なし＝距離 9）。"""
    def fn(X, Y, PSI):
        X = np.asarray(X); Y = np.asarray(Y)
        d = np.full(X.shape, 9.0)
        m = X >= x_wall_from
        d[m] = np.abs(wall_y - Y[m]) - 0.56
        return d
    return fn


def test_default_is_t9_and_zero_is_identical_to_legacy():
    """既定は T9（1.0・2026-08-29）。0.0 を明示すれば wall_fn があっても従来（走路幅だけ）と同一。"""
    # 【T20・2026-08-31】既定を 0.0 へ戻した（T9 の幅ゲートは v<4 を +60-100 秒/レース悪化させていた）
    assert TacticsConfig().sdf_room_m == pytest.approx(0.0)
    t0 = RaceTactics(TacticsConfig(sdf_room_m=0.0)); t1 = RaceTactics(TacticsConfig(sdf_room_m=0.0))
    t1.set_wall_fn(_wall_fn_left_wall_from_x(5.0, 1.0))
    ref = _Ref()
    assert t0._side_room(ref, 0, +1, span=15.0) == t1._side_room(ref, 0, +1, span=15.0) == pytest.approx(2.15)


def test_wall_ahead_in_window_shrinks_room():
    """走路幅は 3.0−0.85=2.15 だが、窓の 10 m 先から y=+1.9 に壁 → 壁距離 1.86 を満たす offset は 0 → 幅 0。"""
    t = RaceTactics(TacticsConfig(sdf_room_m=1.86))
    t.set_wall_fn(_wall_fn_left_wall_from_x(10.0, 1.9))
    ref = _Ref()
    room = t._side_room(ref, 0, +1, span=15.0)
    assert room == pytest.approx(0.0)
    assert t.sdf_room_cut_n == 1 and t.sdf_room_cut_m == pytest.approx(2.15)


def test_wall_far_keeps_corridor_room():
    """壁が窓の外（30 m 先）なら走路幅のまま。"""
    t = RaceTactics(TacticsConfig(sdf_room_m=1.86))
    t.set_wall_fn(_wall_fn_left_wall_from_x(30.0, 1.9))
    ref = _Ref()
    assert t._side_room(ref, 0, +1, span=15.0) == pytest.approx(2.15)
    assert t.sdf_room_cut_n == 0


def test_partial_room_is_the_largest_clear_offset():
    """壁が y=+4.5 なら offset 2.0 で距離 4.5−2.0−0.56=1.94 ≥ 1.86、2.25 で 1.69 < 1.86 → 幅 2.0（走路幅 2.15 より小さい）。"""
    t = RaceTactics(TacticsConfig(sdf_room_m=1.86))
    t.set_wall_fn(_wall_fn_left_wall_from_x(0.0, 4.5))
    ref = _Ref()
    assert t._side_room(ref, 0, +1, span=15.0) == pytest.approx(2.0)
