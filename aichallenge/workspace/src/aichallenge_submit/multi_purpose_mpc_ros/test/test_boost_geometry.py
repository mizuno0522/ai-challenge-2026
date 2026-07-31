"""Unit tests for boost_geometry (pure Python, no rclpy)."""

import numpy as np

from multi_purpose_mpc_ros.boost_geometry import (
    closest_waypoint_id,
    is_start_window,
    is_straight_ahead,
)


def test_closest_waypoint_id_picks_nearest_point():
    x = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    y = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

    assert closest_waypoint_id(x, y, 1.9, 0.1) == 2
    assert closest_waypoint_id(x, y, 0.0, 0.0) == 0
    assert closest_waypoint_id(x, y, 100.0, 0.0) == 4


def test_is_start_window_requires_lap_zero_and_within_time_budget():
    assert is_start_window(lap_count=0, this_lap_time=3.0, start_window_sec=8.0)
    assert not is_start_window(lap_count=0, this_lap_time=8.0, start_window_sec=8.0)
    assert not is_start_window(lap_count=1, this_lap_time=1.0, start_window_sec=8.0)


def test_is_straight_ahead_only_sees_within_lookahead_window():
    # kappa spike sits at index 3; with resolution=1.0 a lookahead of 3m only
    # covers indices [0, 1, 2] (exclusive of the window's far edge).
    kappa = np.array([0.0, 0.0, 0.0, 0.5, 0.0])

    assert is_straight_ahead(kappa, wp_id=0, resolution=1.0, lookahead_m=3.0, kappa_threshold=0.02)
    assert not is_straight_ahead(
        kappa, wp_id=0, resolution=1.0, lookahead_m=4.0, kappa_threshold=0.02)


def test_is_straight_ahead_wraps_around_circular_track():
    # spike at index 0; scanning forward from the last index must wrap around.
    kappa = np.array([0.5, 0.0, 0.0, 0.0, 0.0])

    assert not is_straight_ahead(
        kappa, wp_id=4, resolution=1.0, lookahead_m=2.0, kappa_threshold=0.02)
