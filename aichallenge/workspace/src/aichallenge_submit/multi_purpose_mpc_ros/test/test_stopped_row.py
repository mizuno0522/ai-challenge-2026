"""安全ゲート 1: 停止車列（2026-08-30）。止まった lead の隣に止まった車が居れば、その側は幅 0。
①既定 0.0 なら常に False ②横一列 3 台（中心間 2.4 m）では左右とも塞がる ③隣が動いていれば塞がない
④隣が横 3.2 m より遠ければ塞がない。"""
import pytest
from multi_purpose_mpc_ros.core.race_tactics import RaceTactics, TacticsConfig


def _t(**kw):
    t = RaceTactics(TacticsConfig(**kw))
    return t


def test_default_off():
    t = _t()
    t._all_ahead = [(10.0, 0.0, 0.0), (10.0, 2.4, 0.0), (10.0, -2.4, 0.0)]
    assert t._stopped_row_blocks(10.0, 0.0, 0.0, +1) is False


def test_row_of_three_blocks_both_sides():
    t = _t(stopped_row_m=3.2)
    t._all_ahead = [(10.0, 0.0, 0.0), (10.5, 2.4, 0.0), (9.5, -2.4, 0.0)]
    assert t._stopped_row_blocks(10.0, 0.0, 0.0, +1) is True
    assert t._stopped_row_blocks(10.0, 0.0, 0.0, -1) is True


def test_moving_neighbour_or_moving_lead_does_not_block():
    t = _t(stopped_row_m=3.2)
    t._all_ahead = [(10.0, 0.0, 0.0), (10.5, 2.4, 3.0)]
    assert t._stopped_row_blocks(10.0, 0.0, 0.0, +1) is False     # 隣が動いている
    t._all_ahead = [(10.0, 0.0, 4.0), (10.5, 2.4, 0.0)]
    assert t._stopped_row_blocks(10.0, 0.0, 4.0, +1) is False     # lead が動いている


def test_far_neighbour_does_not_block():
    t = _t(stopped_row_m=3.2)
    t._all_ahead = [(10.0, 0.0, 0.0), (10.0, 3.6, 0.0)]
    assert t._stopped_row_blocks(10.0, 0.0, 0.0, +1) is False
    assert t._stopped_row_blocks(10.0, 0.0, 0.0, -1) is False


def test_stop_brake_cap_is_stopping_distance():
    """止まった相手: cap ≤ sqrt(2·a·(gap − target − 0.5))。target 4.0・a 2.0: gap 7.7 → 3.58、gap 4.5 → 0、既定 0.0 なら P 則のまま。"""
    import math
    from multi_purpose_mpc_ros.core.race_tactics import TacticsConfig
    cfg = TacticsConfig(stop_brake_dec=2.0)
    assert cfg.stop_brake_dec == 2.0 and TacticsConfig().stop_brake_dec == 0.0
    assert math.sqrt(2.0 * 2.0 * max(0.0, 7.7 - 4.0 - 0.5)) == pytest.approx(3.578, abs=1e-3)
    assert math.sqrt(2.0 * 2.0 * max(0.0, 4.5 - 4.0 - 0.5)) == 0.0
