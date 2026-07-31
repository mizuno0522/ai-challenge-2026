"""Unit tests for multi_purpose_mpc_ros.core.utils.wrap_to_pi (pure Python, no rclpy)."""

import math

import numpy as np

from multi_purpose_mpc_ros.core.utils import wrap_to_pi


def test_values_already_in_range_are_unchanged():
    assert wrap_to_pi(0.0) == 0.0
    assert math.isclose(wrap_to_pi(1.0), 1.0)
    assert math.isclose(wrap_to_pi(-1.0), -1.0)


def test_positive_pi_wraps_to_negative_pi():
    # np.mod-based wrapping maps +pi to -pi (half-open interval [-pi, pi)).
    assert math.isclose(wrap_to_pi(math.pi), -math.pi, abs_tol=1e-9)


def test_values_beyond_pi_wrap_into_range():
    assert math.isclose(wrap_to_pi(3 * math.pi), -math.pi, abs_tol=1e-9)
    assert math.isclose(wrap_to_pi(-3 * math.pi), -math.pi, abs_tol=1e-9)
    assert math.isclose(wrap_to_pi(2 * math.pi), 0.0, abs_tol=1e-9)


def test_result_is_always_within_range():
    angles = np.linspace(-50.0, 50.0, 1001)
    wrapped = wrap_to_pi(angles)
    assert np.all(wrapped >= -math.pi)
    assert np.all(wrapped < math.pi)


def test_works_elementwise_on_arrays():
    angles = np.array([0.0, math.pi, 3 * math.pi, -math.pi])
    wrapped = wrap_to_pi(angles)
    expected = np.array([0.0, -math.pi, -math.pi, -math.pi])
    assert np.allclose(wrapped, expected, atol=1e-9)
