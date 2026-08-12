"""Pure geometry/decision helpers for the boost-item supervisor.

Kept free of any ROS/rclpy imports (unlike boost_supervisor.py itself) so
they're directly unit-testable without a ROS environment.
"""

import numpy as np


def closest_waypoint_id(x_arr: np.ndarray, y_arr: np.ndarray, x: float, y: float) -> int:
    return int(np.argmin(np.hypot(x_arr - x, y_arr - y)))


def is_start_window(lap_count: int, this_lap_time: float, start_window_sec: float) -> bool:
    return lap_count == 0 and this_lap_time < start_window_sec


def is_straight_ahead(
        kappa_arr: np.ndarray,
        wp_id: int,
        resolution: float,
        lookahead_m: float,
        kappa_threshold: float) -> bool:
    n = len(kappa_arr)
    window_n = max(1, int(round(lookahead_m / resolution)))
    idx = np.arange(wp_id, wp_id + window_n) % n
    return bool(np.all(np.abs(kappa_arr[idx]) < kappa_threshold))


def straight_run_length(kappa_arr: np.ndarray, wp_id: int, resolution: float,
                        kappa_threshold: float, max_scan_m: float = 200.0) -> float:
    """Length of the contiguous straight starting at wp_id (0.0 if it is not straight)."""
    n = len(kappa_arr)
    max_n = int(max_scan_m / resolution) if resolution > 1e-6 else 0
    i = 0
    while i < max_n and abs(kappa_arr[(wp_id + i) % n]) < kappa_threshold:
        i += 1
    return i * resolution


def distance_into_straight(kappa_arr: np.ndarray, wp_id: int, resolution: float,
                           kappa_threshold: float, max_scan_m: float = 200.0) -> float:
    """How far past the entry of the current straight wp_id already is (0.0 at the entry).

    Boosting at the far end of a straight carries the extra speed into the following
    corner, so the trigger needs to know it is near the beginning, not just on a straight.
    """
    n = len(kappa_arr)
    max_n = int(max_scan_m / resolution) if resolution > 1e-6 else 0
    i = 0
    while i < max_n and abs(kappa_arr[(wp_id - i - 1) % n]) < kappa_threshold:
        i += 1
    return i * resolution


# NOTE: has_clearance_ahead() used to live here. It re-derived "is a rival close ahead"
# from the raw V2X array without excluding ego, so the ego-to-ego gap was always 0 and
# the check never passed. bt_navigator owns that decision now and publishes it as
# /bt_navigator/boost_permitted; see boost_supervisor.BoostSupervisor.
