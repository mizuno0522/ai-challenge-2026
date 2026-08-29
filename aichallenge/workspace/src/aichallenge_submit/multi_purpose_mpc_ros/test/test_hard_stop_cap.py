"""安全ゲート 1: 止まれはハードに（2026-08-30）。cap が hard_stop_cap_mps 未満なら速度入力を cap で切る。
①既定 0.0 では cap=0 でも速度入力が正のまま残り得る（ソフト）②有効なら u_nom の速度は cap 以下・加速は負
③cap が閾値以上（通常の追従）なら何も切らない。"""
import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid


def _solver(**kw):
    n = 200
    x = np.arange(n, dtype=float) * 0.5
    z = np.zeros(n)
    ref = ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(), np.full(n, 3.0), np.full(n, -3.0),
                          _NearestWaypointGrid(x, z, 0.25))
    return MPPI(MPPIConfig(num_samples=64, **kw), ref)


def test_default_is_soft():
    assert MPPIConfig().hard_stop_cap_mps == 0.0


def test_hard_stop_clamps_speed_input_and_brakes():
    s = _solver(hard_stop_cap_mps=0.5)
    steer, accel, _ = s.solve([0.0, 0.0, 0.0, 2.0], obstacles=None, speed_cap=0.0)
    assert float(np.max(s.u_nom[:, 1])) <= 1e-9
    assert accel < 0.0


def test_normal_follow_cap_is_untouched():
    s = _solver(hard_stop_cap_mps=0.5)
    s.solve([0.0, 0.0, 0.0, 2.0], obstacles=None, speed_cap=3.0)
    # 3.0 は閾値以上＝ハードには切らない（ソフト項だけ）。速度入力が cap を超える標本が残り得る
    assert float(np.max(s.u_nom[:, 1])) > 0.0
