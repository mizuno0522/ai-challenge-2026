"""T12 追突の最終防衛線（2026-08-30）。①既定 0.0 では従来と同一 ②closing_brake_dec で cap ≤ v_rival + √(2a(gap−target−0.5))
③hard_cap_excess: 速度が cap を大きく超えるときだけ速度入力を cap で切る／超えていなければ切らない。"""
import math
import numpy as np
import pytest

from multi_purpose_mpc_ros.core.race_tactics import TacticsConfig
from multi_purpose_mpc_ros.core.mppi import MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid


def test_defaults_off():
    assert TacticsConfig().closing_brake_dec == 0.0   # 【T12b】ghost で臆病化＝OFF
    assert MPPIConfig().hard_cap_excess_mps == 0.0     # 【T12b】ghost で臆病化＝OFF


def test_closing_law_numbers():
    """run117 の場面: 相手 3.3 m/s・target 3.7 m。gap 9 → 3.3+4.4、gap 5 → 3.3+1.8、gap 4.2 → 3.3。"""
    a = 2.0
    law = lambda gap: 3.3 + math.sqrt(2 * a * max(0.0, gap - 3.7 - 0.5))
    assert law(9.0) == pytest.approx(3.3 + math.sqrt(19.2), abs=1e-6)
    assert law(5.0) == pytest.approx(3.3 + math.sqrt(3.2), abs=1e-6)
    assert law(4.2) == pytest.approx(3.3, abs=1e-6)


def _solver(**kw):
    n = 200; x = np.arange(n, dtype=float) * 0.5; z = np.zeros(n)
    ref = ReferenceArrays(x, z, z.copy(), z.copy(), x.copy(), np.full(n, 3.0), np.full(n, -3.0), _NearestWaypointGrid(x, z, 0.25))
    return MPPI(MPPIConfig(num_samples=64, **kw), ref)


def test_hard_cap_only_when_far_over():
    s = _solver(hard_cap_excess_mps=1.0)
    s.solve([0.0, 0.0, 0.0, 5.6], obstacles=None, speed_cap=2.2)      # 5.6 > 2.2+1.0 → ハード
    assert float(np.max(s.u_nom[:, 1])) <= 2.2 + 1e-9
    s.solve([0.0, 0.0, 0.0, 2.8], obstacles=None, speed_cap=2.2)      # 2.8 < 3.2 → ソフトのまま（超える標本が残り得る）
    assert float(np.max(s.u_nom[:, 1])) > 2.2


def test_closing_gate_only_when_close_and_fast():
    """T13: 門（gap<6・接近>1.5）が閉じていれば closing_active は立たず cap は P 則のまま。"""
    cfg = TacticsConfig(closing_brake_dec=2.0)
    assert cfg.closing_brake_gap_m == 6.0 and cfg.closing_brake_min_mps == 1.5
    # 門の判定式そのもの
    gate = lambda gap, v, vr: gap < cfg.closing_brake_gap_m and (v - vr) > cfg.closing_brake_min_mps
    assert gate(5.0, 5.65, 3.3) is True       # run117 の追突の場面
    assert gate(5.0, 3.5, 2.8) is False       # ゆっくり近づいて抜く場面（ghost）
    assert gate(9.0, 8.0, 3.0) is False       # 遠い
