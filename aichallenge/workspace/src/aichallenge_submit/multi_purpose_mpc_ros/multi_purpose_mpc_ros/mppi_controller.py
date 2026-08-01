"""MPPI を ROS ノードとして動かす。

役割は「他車が絡む場面だけを担当する追従制御器」。清走は従来どおり NMPC が担い、
control_selector が 0.25秒のクロスフェードで切り替える。

NMPC との決定的な違い
---------------------
NMPC は参照経路を横にずらしてもらわないと避けられず、その指令は QP の都合で
ほとんど実行されない（実測のオフセット実現率 +0.23）。MPPI は他車を**コスト**として
直接持つので、参照経路は素の（ずらしていない）レースラインのままでよい。
避けるかどうか・どちらへ避けるかは、壁コストと他車コストの綱引きが決める。

engage（MPPI へ渡す）条件
-------------------------
「前方に追い越し得る車がいるときだけ入り、一度入ったらラッチし、ラインへ復帰・
単独・走れていることを確認してから返す」。全方位の距離だけで判定すると、10〜15m を
うろつく相手でトリガが点滅して切替が毎秒往復する（1位チームが実測27〜29回/走行と
記録している）。
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_planning_msgs.msg import Trajectory
from v2x_msgs.msg import V2XVehiclePositionArray

from multi_purpose_mpc_ros.core.mppi import (
    MPPI, MPPIConfig, ReferenceArrays, _NearestWaypointGrid)


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MppiControllerNode(Node):
    def __init__(self):
        super().__init__("mppi_controller")

        self._rate = self.declare_parameter("control_rate", 30.0).value
        self._idle_rate = self.declare_parameter("idle_control_rate", 15.0).value
        # engage 条件
        self._emergency_dist = self.declare_parameter("emergency_dist", 5.0).value
        self._trigger_dist = self.declare_parameter("trigger_dist", 14.0).value
        self._lane_halfwidth = self.declare_parameter("lane_halfwidth", 1.6).value
        self._release_clear_dist = self.declare_parameter("release_clear_dist", 12.0).value
        self._release_cte = self.declare_parameter("release_cte", 0.5).value
        self._release_head = self.declare_parameter("release_head", 0.25).value
        self._release_speed = self.declare_parameter("release_speed", 3.0).value
        self._release_hold = self.declare_parameter("release_hold", 1.0).value
        self._min_engage_speed = self.declare_parameter("min_engage_speed", 3.0).value
        self._max_head_err = self.declare_parameter("max_head_err", 0.6).value
        self._gain = self.declare_parameter("steering_tire_angle_gain_var", 1.639).value

        cfg = MPPIConfig(
            num_samples=int(self.declare_parameter("num_samples", 256).value),
            horizon=int(self.declare_parameter("horizon", 33).value),
            rollout_dt=self.declare_parameter("rollout_dt", 0.08).value,
            temperature=self.declare_parameter("temperature", 55.0).value,
            ay_max=self.declare_parameter("ay_max", 11.5).value,
            a_max=self.declare_parameter("a_max", 1.5).value,
            # コスト重みは走行中に振れるようにする。MPPI の調整はここが主戦場で、
            # 再ビルドを挟むと1本8分かかるため ros2 param で回せることが効く。
            w_cte=self.declare_parameter("w_cte", 40.0).value,
            w_head=self.declare_parameter("w_head", 20.0).value,
            w_speed=self.declare_parameter("w_speed", 6.0).value,
            w_prog=self.declare_parameter("w_prog", 1.0).value,
            w_obs=self.declare_parameter("w_obs", 800.0).value,
            sigma_steer=self.declare_parameter("sigma_steer", 0.055).value,
        )
        self._cfg = cfg
        self._mppi = None            # 軌道を受け取ってから作る
        self._ref_built_from = None

        self._ego_vehicle_id = self.declare_parameter("ego_vehicle_id", "").value
        self._odom = None
        self._rivals = []
        self._v2x_prev = {}     # vehicle_id -> (x, y, t)
        self._v2x_vel = {}      # vehicle_id -> (vx, vy)
        self._engaged = False
        self._release_since = None
        self._solve_ms = []

        self.create_subscription(
            Odometry, "/localization/kinematic_state", self._on_odom, 1)
        # simple_trajectory_generator は BEST_EFFORT/KEEP_LAST(1) で出す。rclpy の既定は
        # RELIABLE なので、合わせないと購読が QoS 不一致で1通も届かない。
        traj_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            Trajectory, "/planning/scenario_planning/trajectory", self._on_traj, traj_qos)
        self.create_subscription(
            V2XVehiclePositionArray, "/v2x/vehicle_positions", self._on_v2x, 1)

        self._cmd_pub = self.create_publisher(
            AckermannControlCommand, "/control/command/control_cmd_mppi", 1)
        self._engage_pub = self.create_publisher(Bool, "/control/overtake_active", 1)

        self.create_timer(1.0 / max(self._rate, 1.0), self._tick)
        self.get_logger().info(
            f"MPPI controller ready (K={cfg.num_samples}, N={cfg.horizon}, "
            f"rate={self._rate}Hz)")

    # ------------------------------------------------------------------
    def _on_odom(self, msg):
        self._odom = msg

    def _on_v2x(self, msg):
        """V2X は位置しか持たないので、ID ごとに差分して速度を作る。

        自車の除外は bt_navigator と同じ規約: ego_vehicle_id が指定されていればそれ、
        空なら自車位置から 0.5m 以内の点。
        """
        t = self.get_clock().now().nanoseconds / 1e9
        ego = None if self._odom is None else self._odom.pose.pose.position
        rivals = []
        for v in msg.vehicles:
            vid = v.vehicle_id
            x, y = float(v.position.x), float(v.position.y)
            if self._ego_vehicle_id and vid == self._ego_vehicle_id:
                continue
            if (not self._ego_vehicle_id and ego is not None
                    and math.hypot(x - ego.x, y - ego.y) < 0.5):
                continue
            vx = vy = 0.0
            prev = self._v2x_prev.get(vid)
            if prev is not None:
                dt = t - prev[2]
                # 位置飛びと同一スタンプは捨てる（速度が発散して幻の脅威になる）
                if 1e-3 < dt < 1.0 and math.hypot(x - prev[0], y - prev[1]) < 5.0:
                    vx = (x - prev[0]) / dt
                    vy = (y - prev[1]) / dt
                else:
                    vx, vy = self._v2x_vel.get(vid, (0.0, 0.0))
            # 差分速度は荒いので一次で均す
            ovx, ovy = self._v2x_vel.get(vid, (vx, vy))
            vx, vy = 0.5 * ovx + 0.5 * vx, 0.5 * ovy + 0.5 * vy
            self._v2x_vel[vid] = (vx, vy)
            self._v2x_prev[vid] = (x, y, t)
            rivals.append((x, y, vx, vy))
        self._rivals = rivals

    def _on_traj(self, msg):
        """参照経路を作る。素の軌道をそのまま使う（横にずらしてもらう必要はない）。

        毎回作り直すと最近傍格子の再構築が重いので、点の数と代表点が変わったときだけ。
        """
        if not msg.points:
            return
        n = len(msg.points)
        sig = (n,
               round(msg.points[0].pose.position.x, 1),
               round(msg.points[n // 2].pose.position.x, 1))
        if sig == self._ref_built_from:
            return
        x = np.array([p.pose.position.x for p in msg.points])
        y = np.array([p.pose.position.y for p in msg.points])
        # 【姿勢は点列から作る・2026-08-01】軌道点のクォータニオンを使うと、bt_navigator が
        # 経路を横にずらしたときに姿勢が元のままだったり、生成元が埋め忘れていたりして
        # 方位誤差が丸ごと壊れる（実測で head が常に±3rad付近になり、engage が解除条件
        # |head|<0.25 を永久に満たさなくなった）。位置だけは必ず正しいので幾何から作る。
        psi = np.arctan2(np.diff(y, append=y[0]), np.diff(x, append=x[0]))
        ds = np.hypot(np.diff(x, append=x[0]), np.diff(y, append=y[0]))
        s = np.concatenate([[0.0], np.cumsum(ds)[:-1]])
        dpsi = np.diff(psi, append=psi[0])
        dpsi = (dpsi + np.pi) % (2 * np.pi) - np.pi
        kappa = dpsi / np.maximum(ds, 1e-3)
        # 走路幅はここでは持てない（占有格子は NMPC 側）。当面は一定値を置き、
        # 壁は w_bound / w_wall のコストで見る。実測幅を使うなら
        # path_constraints トピックから取り込むこと。
        ub = np.full_like(x, 2.2)
        lb = np.full_like(x, -2.2)
        t0 = time.perf_counter()
        ref = ReferenceArrays(x, y, psi, kappa, s, ub, lb,
                              _NearestWaypointGrid(x, y, 0.25))
        self._mppi = MPPI(self._cfg, ref)
        self._ref_built_from = sig
        self.get_logger().info(
            f"MPPI 参照経路を再構築: {n} 点 ({1e3*(time.perf_counter()-t0):.0f}ms)")

    # ------------------------------------------------------------------
    def _ego_state(self):
        p = self._odom.pose.pose
        v = float(self._odom.twist.twist.linear.x)
        return np.array([p.position.x, p.position.y, _yaw_from_quat(p.orientation), v])

    def _update_engage(self, state, rivals, cte, head):
        """engage をラッチ付きで更新する。点滅させないことが最優先。"""
        if not rivals:
            near = float("inf")
            lead = None
        else:
            d = [math.hypot(rx - state[0], ry - state[1]) for rx, ry, _, _ in rivals]
            near = min(d)
            # 前方かつ同一レーンの車を lead とする（真横の車では仕掛けない）
            lead = None
            for (rx, ry, _, _), dist in zip(rivals, d):
                dx, dy = rx - state[0], ry - state[1]
                lon = math.cos(state[2]) * dx + math.sin(state[2]) * dy
                lat = -math.sin(state[2]) * dx + math.cos(state[2]) * dy
                if lon > 0.0 and abs(lat) <= self._lane_halfwidth and dist <= self._trigger_dist:
                    lead = dist if lead is None else min(lead, dist)

        if not self._engaged:
            # 【走れているときだけ渡す・2026-08-01】自車が止まっている/横を向いている状態で
            # MPPI に渡すと、復帰動作と喧嘩して深いスピンになる（1位チームも同じ失敗を
            # 記録している）。スタンディングスタートでは前走車が必ず 14m 以内に居るため、
            # 速度ガードが無いと開始直後から MPPI が全区間を握ってしまう。
            healthy = state[3] > self._min_engage_speed and abs(head) < self._max_head_err
            if near <= self._emergency_dist or (lead is not None and healthy):
                self._engaged = True
                self._release_since = None
            return

        # 解除条件がすべて揃ってから release_hold 秒だけ継続したら返す
        ok = (near > self._release_clear_dist and abs(cte) < self._release_cte
              and abs(head) < self._release_head and state[3] > self._release_speed)
        now = self.get_clock().now()
        if not ok:
            self._release_since = None
            return
        if self._release_since is None:
            self._release_since = now
        elif (now - self._release_since).nanoseconds / 1e9 >= self._release_hold:
            self._engaged = False
            self._release_since = None

    # ------------------------------------------------------------------
    def _tick(self):
        if self._odom is None or self._mppi is None:
            return
        state = self._ego_state()
        rivals = self._rivals

        ref = self._mppi.ref
        wp = int(ref.grid.query(np.array([state[0]]), np.array([state[1]]))[0])
        dx, dy = state[0] - ref.x[wp], state[1] - ref.y[wp]
        cte = math.cos(ref.psi[wp]) * dy - math.sin(ref.psi[wp]) * dx
        head = (state[2] - ref.psi[wp] + math.pi) % (2 * math.pi) - math.pi

        if not getattr(self, "_diag_done", False):
            self._diag_done = True
            q = self._odom.pose.pose.orientation
            self.get_logger().warn(
                f"[診断] 自車 yaw={state[2]:+.3f} (quat x={q.x:+.3f} y={q.y:+.3f} "
                f"z={q.z:+.3f} w={q.w:+.3f})  wp={wp} ref.psi={ref.psi[wp]:+.3f} "
                f"head={head:+.3f}  自車xy=({state[0]:.1f},{state[1]:.1f}) "
                f"wp_xy=({ref.x[wp]:.1f},{ref.y[wp]:.1f}) "
                f"次wp_xy=({ref.x[(wp+1) % len(ref.x)]:.1f},{ref.y[(wp+1) % len(ref.x)]:.1f})")

        self._update_engage(state, rivals, cte, head)
        self._engage_pub.publish(Bool(data=self._engaged))

        t0 = time.perf_counter()
        steer, accel, _ = self._mppi.solve(state, rivals if rivals else None)
        self._solve_ms.append(1e3 * (time.perf_counter() - t0))
        if len(self._solve_ms) >= 200:
            a = np.array(self._solve_ms); self._solve_ms = []
            self.get_logger().info(
                f"[mppi] solve 中央値{np.median(a):.2f}ms p95 {np.percentile(a,95):.2f}ms "
                f"engaged={self._engaged} cte={cte:+.2f} head={head:+.2f} "
                f"他車{len(rivals)}台 w_cte={self._cfg.w_cte:.0f}")
        # 走行中に重みを差し替えられるようにする（再ビルド無しで A/B するため）
        for name in ("w_cte", "w_head", "w_speed", "w_prog", "w_obs", "sigma_steer"):
            v = self.get_parameter(name).value
            if getattr(self._cfg, name) != v:
                setattr(self._cfg, name, v)
                self.get_logger().warn(f"[mppi] {name} -> {v}")

        msg = AckermannControlCommand()
        msg.stamp = self.get_clock().now().to_msg()
        msg.lateral.stamp = msg.stamp
        msg.longitudinal.stamp = msg.stamp
        # NMPC と同じく、車両側のゲインで割ってから出す
        msg.lateral.steering_tire_angle = float(steer / self._gain)
        msg.longitudinal.acceleration = float(accel)
        msg.longitudinal.speed = float(max(0.0, state[3] + accel * 0.1))
        self._cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MppiControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
