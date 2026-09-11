"""§119.3 遅い相手だけ門を狭める（slow_gate_rival_mps）。

1 tick 限りの上書きが「lead が遅いときだけ」効き、tick の後に元へ戻ることを見る。
陽性対照: 同じ場面で lead を速くすると上書きされない。
"""
import dataclasses
import numpy as np
import pytest

from multi_purpose_mpc_ros.core.mppi import ReferenceArrays, _NearestWaypointGrid
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _ref(n=200, spacing=1.0, ub=6.0, lb=-6.0):
    x = np.arange(n, dtype=float) * spacing
    y = np.zeros(n); psi = np.zeros(n); kappa = np.zeros(n); s = x.copy()
    return ReferenceArrays(x, y, psi, kappa, s, np.full(n, ub), np.full(n, lb),
                           _NearestWaypointGrid(x, y, 0.25))


def _tick(tac, lead_speed, rival_gap=8.0):
    ref = _ref()
    state = (50.0, 0.0, 0.0, 6.0)
    rivals = [(50.0 + rival_gap, 0.0, lead_speed, 0.0)]
    seen = {}
    orig = tac._update_core
    def spy(*a, **k):
        try:
            return orig(*a, **k)
        finally:
            seen["need"] = tac.cfg.pass_gate_need
            seen["clr"] = tac.cfg.pass_clearance
    tac._update_core = spy
    tac.update(ref, state, 0.0, 0.0, rivals, 0.05, float("inf"))
    return seen


def _tac(**kw):
    cfg = TacticsConfig(slow_gate_rival_mps=3.0, slow_pass_gate_need=1.6,
                        slow_pass_clearance=1.5, **kw)
    return RaceTactics(cfg)


def test_slow_lead_narrows_gate_for_the_tick():
    tac = _tac()
    seen = _tick(tac, lead_speed=2.5)
    assert seen["need"] == pytest.approx(1.6)
    assert seen["clr"] == pytest.approx(1.5)
    assert tac.slow_gate_overlay_sec > 0.0


def test_restored_after_tick():
    tac = _tac()
    _tick(tac, lead_speed=2.5)
    assert tac.cfg.pass_gate_need == pytest.approx(1.9)
    assert tac.cfg.pass_clearance == pytest.approx(1.7)


def test_fast_lead_is_untouched():        # 陽性対照
    tac = _tac()
    seen = _tick(tac, lead_speed=4.5)
    assert seen["need"] == pytest.approx(1.9)
    assert seen["clr"] == pytest.approx(1.7)
    assert getattr(tac, "slow_gate_overlay_sec", 0.0) == 0.0


def test_threshold_is_strict_less_than():
    tac = _tac()
    seen = _tick(tac, lead_speed=3.0)
    assert seen["need"] == pytest.approx(1.9)


def test_disabled_by_default():
    tac = RaceTactics(TacticsConfig())
    seen = _tick(tac, lead_speed=2.5)
    assert seen["need"] == pytest.approx(1.9)
    assert seen["clr"] == pytest.approx(1.7)


def test_no_lead_no_overlay():
    tac = _tac()
    ref = _ref(); state = (50.0, 0.0, 0.0, 6.0)
    tac.update(ref, state, 0.0, 0.0, [], 0.05, float("inf"))
    assert getattr(tac, "slow_gate_overlay_sec", 0.0) == 0.0
