#!/usr/bin/env python3
"""Boost-item supervisor.

Watches AWSIM's official boost-item interface (`/awsim/status` /
`/awsim/cmd`, see the sw-class interface spec) and fires the turbo boost
independently of the MPC controller. Boosts are limited (2 per race), so they are
spent at the ENTRY of a straight long enough to be worth it, anywhere on the lap --
firing near the end of a straight would only carry the extra speed into the corner.

Whether the way ahead is clear of rivals is *not* decided here. bt_navigator
already tracks the vehicles ahead (with ego correctly excluded from the V2X
array) and knows whether it is currently commanding an emergency stop or a
stuck-escape maneuver, so it owns that call and publishes it as
`/bt_navigator/boost_permitted`. This node stays the AWSIM protocol driver:
race state, track geometry, and the trigger pulse.
"""

import csv

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32MultiArray

from multi_purpose_mpc_ros.boost_geometry import (
    closest_waypoint_id,
    distance_into_straight,
    straight_run_length,
)


class BoostSupervisor(Node):

    # /awsim/status field indices (std_msgs/Float32MultiArray, 7 floats)
    _IDX_LAP_COUNT = 1
    _IDX_LAP_TIME = 2
    _IDX_BOOST_REMAINING = 5
    _IDX_IS_BOOSTING = 6

    def __init__(self):
        super().__init__('boost_supervisor')

        self.declare_parameter('trajectory_csv', '')
        self.declare_parameter('control_rate_hz', 20.0)
        # Boosts are a limited resource (2 per race), so spend them where they pay:
        # at the ENTRY of a long straight. Firing near the end just carries the extra
        # speed into the following corner.
        self.declare_parameter('min_straight_m', 18.0)
        self.declare_parameter('max_entry_m', 6.0)
        self.declare_parameter('boost_cooldown_sec', 15.0)
        self.declare_parameter('straight_lookahead_m', 15.0)
        self.declare_parameter('straight_kappa_threshold', 0.02)
        # Only purpose: stop a boost being spent while the car sits on the grid waiting
        # for the green light. It must NOT hold the boost back past the launch.
        #
        # 2026-07-28, measured: this was first set to 3.0 on the assumption that a boost
        # at a standstill is thrown away. The A/B says the opposite -- with the grid boost
        # the opening lap ran 47.56 s, without it 51.27 s on a line that was otherwise
        # ~1.9 s/lap quicker. Acceleration is what limits this car (commanding 1.0 m/s^2
        # yields ~0.4), so the standing start is the single most valuable place to spend
        # one. 0.5 m/s fires the moment the car rolls off the line and still cannot be
        # satisfied before the start.
        self.declare_parameter('min_speed_mps', 0.5)
        # When bt_navigator is running it owns the "is it clear ahead" decision and
        # this node must not fire without its permission. When it is not running
        # (other tracks / non-MPC control methods) there is nobody to ask, so fall
        # back to firing on the race-state and geometry gates alone. The launch file
        # wires this to the same condition that decides whether bt_navigator starts.
        self.declare_parameter('require_permission', True)
        # 【撃つ場所を2本の長い直線に限る・2026-08-04】
        # これまでは「18m以上の直線の入口(6m以内)」ならどこでもよかった。コース図で
        # 数えると条件を満たす直線は6本あり、短いほうで撃つと加速しきる前にコーナーへ
        # 入ってしまう。長さで上位2本 s=26-63(37m) と s=132-167(35m) に限定する。
        # ⚠️ s はここで読む trajectory_csv 上の距離。MPC と同じ CSV を渡すこと。
        # 空リストにすると従来の「直線の入口」判定に戻る。
        self.declare_parameter('boost_windows_s', [26.0, 63.0, 132.0, 167.0])
        # 区間に入っていても、残りがこれ未満なら撃たない（加速が乗る前に終わる）。
        self.declare_parameter('window_min_remaining_m', 20.0)
        # 【速度が落ちているときだけ撃つ】直線をすでに全開で走れているなら、ブーストの
        # 上積みは小さい。前が詰まって速度を失ったあとの立ち上がりに使うほうが戻りが
        # 大きい。この車の直線の頭打ちは実測で 8.5〜9.5 m/s なので、それを下回る値。
        self.declare_parameter('max_speed_to_boost_mps', 7.0)

        csv_path = self.get_parameter('trajectory_csv').get_parameter_value().string_value
        if not csv_path:
            raise RuntimeError('boost_supervisor requires the trajectory_csv parameter')

        self._s, self._x, self._y, self._kappa = self._load_trajectory(csv_path)
        self._resolution = float(np.mean(np.diff(self._s)))
        self._track_length = float(self._s[-1] + self._resolution)

        self._min_straight_m = float(self.get_parameter('min_straight_m').value)
        self._max_entry_m = float(self.get_parameter('max_entry_m').value)
        self._boost_cooldown = Duration(seconds=float(self.get_parameter('boost_cooldown_sec').value))
        self._straight_lookahead_m = float(self.get_parameter('straight_lookahead_m').value)
        self._straight_kappa_threshold = float(self.get_parameter('straight_kappa_threshold').value)
        self._min_speed_mps = float(self.get_parameter('min_speed_mps').value)
        self._require_permission = bool(self.get_parameter('require_permission').value)
        self._boost_windows = self._parse_windows(
            self.get_parameter('boost_windows_s').value)
        self._window_min_remaining_m = float(
            self.get_parameter('window_min_remaining_m').value)
        self._max_speed_to_boost = float(self.get_parameter('max_speed_to_boost_mps').value)

        self._odom = None
        self._boost_remaining = 0.0
        self._is_boosting = False
        self._lap_count = 0
        self._this_lap_time = 0.0
        self._last_fired_at = None
        # None = bt_navigator has never reported in yet (distinct from an explicit deny).
        self._boost_permitted = None

        self.create_subscription(Odometry, '/localization/kinematic_state', self._odom_cb, 1)
        self.create_subscription(Float32MultiArray, '/awsim/status', self._status_cb, 1)
        self.create_subscription(Bool, '/bt_navigator/boost_permitted', self._permission_cb, 1)
        self._cmd_pub = self.create_publisher(Float32MultiArray, '/awsim/cmd', 1)

        control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(1.0 / control_rate_hz, self._on_timer)

    @staticmethod
    def _load_trajectory(csv_path: str):
        s, x, y, kappa = [], [], [], []
        with open(csv_path) as f:
            for row in csv.DictReader(f):
                s.append(float(row['s_m']))
                x.append(float(row['x_m']))
                y.append(float(row['y_m']))
                kappa.append(float(row['kappa_radpm']))
        return np.array(s), np.array(x), np.array(y), np.array(kappa)

    def _odom_cb(self, msg: Odometry) -> None:
        self._odom = msg

    def _status_cb(self, msg: Float32MultiArray) -> None:
        self._lap_count = int(msg.data[self._IDX_LAP_COUNT])
        self._this_lap_time = float(msg.data[self._IDX_LAP_TIME])
        self._boost_remaining = float(msg.data[self._IDX_BOOST_REMAINING])
        self._is_boosting = msg.data[self._IDX_IS_BOOSTING] > 0.5

    def _permission_cb(self, msg: Bool) -> None:
        self._boost_permitted = msg.data

    def _closest_wp_id(self, x: float, y: float) -> int:
        return closest_waypoint_id(self._x, self._y, x, y)

    def _is_straight_entry(self, wp_id: int) -> bool:
        """True at the start of a straight long enough to be worth a boost."""
        run = straight_run_length(
            self._kappa, wp_id, self._resolution, self._straight_kappa_threshold)
        if run < self._min_straight_m:
            return False
        entry = distance_into_straight(
            self._kappa, wp_id, self._resolution, self._straight_kappa_threshold)
        return entry <= self._max_entry_m

    def _parse_windows(self, raw) -> list:
        """[lo, hi, lo, hi, ...] を [(lo, hi), ...] にする。奇数個なら末尾を捨てる。"""
        vals = [float(z) for z in (raw or [])]
        if len(vals) % 2 == 1:
            self.get_logger().warn(
                f'boost_windows_s の要素数が奇数({len(vals)})。末尾を無視する')
            vals = vals[:-1]
        out = []
        for lo, hi in zip(vals[0::2], vals[1::2]):
            if hi <= lo:
                self.get_logger().warn(f'boost_windows_s の区間 [{lo}, {hi}] を無視する')
                continue
            out.append((lo, hi))
        return out

    def _window_remaining_m(self, s_now: float):
        """今いるブースト区間の残り[m]。区間外なら None。"""
        for lo, hi in self._boost_windows:
            if lo <= s_now <= hi:
                return hi - s_now
        return None

    def _is_permitted_by_planner(self) -> bool:
        if not self._require_permission:
            return True
        if self._boost_permitted is None:
            self.get_logger().warn(
                'Boost is ready but /bt_navigator/boost_permitted has never been '
                'received. Set require_permission:=false if bt_navigator is not part '
                'of this configuration.',
                throttle_duration_sec=5.0)
            return False
        return self._boost_permitted

    def _publish_cmd(self, value: float) -> None:
        msg = Float32MultiArray()
        msg.data = [value]
        self._cmd_pub.publish(msg)

    def _fire(self) -> None:
        """Send the trigger exactly the way teleop_manager does.

        teleop_manager::publish_turbo() is the only implementation of this
        interface with a track record (it is what the gamepad boost button
        drives), and it publishes [1.0] immediately followed by [0.0] -- AWSIM
        toggles on the rising edge and the 0.0 re-arms it. This node used to
        hold 1.0 for pulse_duration_sec instead, which puts several 1.0 messages
        on the wire per press; if AWSIM toggles per message rather than per edge
        that spends both boosts at once and leaves the flag inverted. Matching
        the known-good sequence costs nothing and removes the guess.
        """
        self._publish_cmd(1.0)
        self._publish_cmd(0.0)
        # 【★発火の計器・2026-09-08 §89.3】これまで _fire は 1 行もログを出さず、
        # 録画 bag にも /awsim/status が無かったので「発火したか」を誰も測れなかった。
        # 過去の「ブーストは効果なし」判定も発火数の出所を再現できない。
        self._fire_n = getattr(self, "_fire_n", 0) + 1
        try:
            o = self._odom
            self.get_logger().warn(
                f"🚀ブースト発火 #{self._fire_n} v={float(o.twist.twist.linear.x):.2f}m/s "
                f"残{self._boost_remaining:.0f} 周{self._lap_count}")
        except Exception:  # noqa: BLE001
            self.get_logger().warn(f"🚀ブースト発火 #{self._fire_n}")

    def _on_timer(self) -> None:
        now = self.get_clock().now()

        if self._odom is None:
            return
        if self._boost_remaining <= 0.0 or self._is_boosting:
            return
        if self._odom.twist.twist.linear.x < self._min_speed_mps:
            return  # not racing yet (or stopped); a boost here would be thrown away
        if self._last_fired_at is not None and now - self._last_fired_at < self._boost_cooldown:
            return  # do not spend both boosts on the same straight

        pose = self._odom.pose.pose.position
        wp_id = self._closest_wp_id(pose.x, pose.y)
        speed = float(self._odom.twist.twist.linear.x)
        s_now = float(self._s[wp_id])

        if self._boost_windows:
            remaining = self._window_remaining_m(s_now)
            if remaining is None or remaining < self._window_min_remaining_m:
                return  # 指定した長い直線の中で、加速が乗りきるだけ残っている場所だけ
            if speed > self._max_speed_to_boost:
                return  # すでに出ているので温存する
            where = f's={s_now:.0f}m (残り{remaining:.0f}m)'
        else:
            if not self._is_straight_entry(wp_id):
                return
            where = f'wp {wp_id}'
        if not self._is_permitted_by_planner():
            return

        self.get_logger().info(
            f'Boost triggered at {where} v={speed:.1f}m/s (lap={self._lap_count}, '
            f'lap_time={self._this_lap_time:.1f}s, remaining={self._boost_remaining:.0f})')
        self._last_fired_at = now
        self._fire()


def main(args=None):
    rclpy.init(args=args)
    node = BoostSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
