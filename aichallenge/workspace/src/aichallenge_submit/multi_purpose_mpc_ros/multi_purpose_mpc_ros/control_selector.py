"""NMPC と MPPI の指令を切り替えて /control/command/control_cmd へ出す。

なぜ独立したノードにするのか
----------------------------
2つの制御器を同じトピックへ publish させると、1周期に矛盾した指令が2つ流れる。
どちらが最後に届くかで挙動が変わり、A/B が成立しない。出口を1つに絞る。

切り替えは段差になるので 0.25秒かけてクロスフェードする。ただし**相手側の指令が
新鮮なときだけ**混ぜる。片側が止まっている（起動直後・落ちた・アイドルレートが低すぎる）
ときに古い値と混ぜると、かえって段差が大きくなるため。

engage 信号は MPPI 側が `/control/mppi_engaged` に出す（2026-08-11 に
`/control/overtake_active` から分離。あちらは bt_navigator も publish しており、
BT の追い越し状態で制御器が 7Hz で振動していた）。MPPI が選ばれていない間も
この信号は出し続ける必要がある（選ばれていないと止まる実装にすると、一度 NMPC へ
戻ったあと二度と MPPI に入れなくなる）。
"""

import rclpy
from rclpy.node import Node
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_vehicle_msgs.msg import GearCommand
from std_msgs.msg import Bool, Float32MultiArray


class ControlSelector(Node):
    def __init__(self):
        super().__init__("control_selector")

        self._crossfade_sec = self.declare_parameter("crossfade_sec", 0.25).value
        # 相手側の指令がこの時間以内に届いていなければ混ぜない（生の切り替えになる）。
        self._peer_stale_sec = self.declare_parameter("peer_stale_sec", 0.2).value
        self._rate = self.declare_parameter("publish_rate", 40.0).value

        self._cmd_nmpc = None
        self._cmd_mppi = None
        self._t_nmpc = None
        self._t_mppi = None
        self._use_mppi = False
        self._blend = 0.0          # 0.0 = NMPC, 1.0 = MPPI
        self._last_tick = None

        self.create_subscription(
            AckermannControlCommand, "/control/command/control_cmd_nmpc",
            self._on_nmpc, 1)
        self.create_subscription(
            AckermannControlCommand, "/control/command/control_cmd_mppi",
            self._on_mppi, 1)
        self.create_subscription(
            Bool, "/control/mppi_engaged", self._on_engage, 1)
        # 【後退脱出は最優先・2026-08-01】後退は bt_navigator の要求を受けて
        # mpc_controller が NMPC 側の出力として代行する。これをクロスフェードで
        # MPPI と混ぜると後退指令が薄まり、楔から抜けられなくなる。要求が来ている
        # 間はフェードを飛ばして NMPC を素通しする。
        self._reverse_until = None
        self.create_subscription(
            Float32MultiArray, "/control/mpc/reverse_request", self._on_reverse, 1)

        # 【復帰は絶対優先・2026-08-01】stuck_recovery ノードが active を立てている間は
        # その指令だけを素通しする。クロスフェードで混ぜると後退指令が薄まって楔から
        # 抜けられない。ギアもこのノードのものを転送する（後退にはギアが要る）。
        self._recovery_cmd = None
        self._recovery_gear = None
        self._recovery_active = False
        # 復帰から戻ったあと、この時間は NMPC に固定する
        self._settle_sec = self.declare_parameter("settle_after_recovery_sec", 2.0).value
        self._settle_until = None
        self.create_subscription(
            AckermannControlCommand, "/control/recovery/control_cmd",
            self._on_recovery_cmd, 1)
        self.create_subscription(
            GearCommand, "/control/recovery/gear_cmd", self._on_recovery_gear, 1)
        self.create_subscription(
            Bool, "/control/recovery/active", self._on_recovery_active, 1)
        # 【脱出が出力を握っている間はそれを通す・2026-08-21】
        # 復帰の判断は bt_navigator（独立ノード）が持ち、mpc_controller は QP を
        # 飛ばして実行するだけ。ところが下の判定は**中継ギアが REVERSE のときだけ**
        # 素通ししていたので、脱出の**前進相（ギアは DRIVE）**は追従器の出力に
        # 上書きされていた。MPPI を常時 engage にする構成では毎回それが起きる。
        # 誰が運転していても復帰が同じように効くように、明示の信号で通す。
        self._escape_owns_t = None
        self.create_subscription(
            Bool, "/control/escape/owns_output", self._on_escape_owns, 1)
        # 【mpc_controller のギアを中継する・2026-08-11 実測で追加】
        # 上流は suppress_gear で発行を止めているが、脱出の後退では REVERSE が要る。
        # 中継が無いと下の「通常時は DRIVE」が常に勝ち、**後退ギアが車に届かない**。
        # 実測の被害は mpc_controller._publish_gear のコメント参照（0周・v<0.5 97.9%）。
        self._mpc_gear = None
        self._mpc_gear_t = None
        self.create_subscription(
            GearCommand, "/control/mpc/gear_cmd", self._on_mpc_gear, 1)
        self._pub_gear = self.create_publisher(
            GearCommand, "/control/command/gear_cmd", 1)

        self._pub = self.create_publisher(
            AckermannControlCommand, "/control/command/control_cmd", 1)
        self.create_timer(1.0 / max(self._rate, 1.0), self._tick)
        self.get_logger().info(
            f"control_selector ready (crossfade={self._crossfade_sec}s, rate={self._rate}Hz)")

    # ------------------------------------------------------------------
    def _on_nmpc(self, msg):
        self._cmd_nmpc = msg
        self._t_nmpc = self.get_clock().now()

    def _on_mppi(self, msg):
        self._cmd_mppi = msg
        self._t_mppi = self.get_clock().now()

    def _on_engage(self, msg: Bool):
        if bool(msg.data) != self._use_mppi:
            self._use_mppi = bool(msg.data)
            self.get_logger().warn(
                f"control mode -> {'MPPI (overtake)' if self._use_mppi else 'NMPC (clean)'} "
                f"({self._crossfade_sec}s クロスフェード)")

    def _on_escape_owns(self, msg):
        if bool(msg.data):
            self._escape_owns_t = self.get_clock().now()

    def _escape_owns(self) -> bool:
        # 出し手は真だけを流す（止まったら終わり）ので freshness で判定する。
        return (self._escape_owns_t is not None
                and (self.get_clock().now() - self._escape_owns_t).nanoseconds / 1e9 < 0.3)

    def _on_recovery_cmd(self, msg):
        self._recovery_cmd = msg

    def _on_recovery_gear(self, msg):
        self._recovery_gear = msg

    def _on_recovery_active(self, msg):
        if bool(msg.data) != self._recovery_active:
            self._recovery_active = bool(msg.data)
            if not self._recovery_active:
                # 【復帰直後は切替を禁止する・2026-08-02 実測で追加】
                # 実機の時系列を見ると、復帰が終わった直後に NMPC <-> MPPI が
                # 1〜2秒間隔で往復していた（164.5s/164.6s、167.0s/167.1s、
                # 177.7s/177.8s ...）。復帰から戻った車は姿勢も速度も乱れており、
                # そこで追従器を渡すと安定しない。落ち着くまで NMPC に固定する。
                self._settle_until = self.get_clock().now() + rclpy.duration.Duration(
                    seconds=self._settle_sec)
            self.get_logger().warn(
                f"control mode -> {'RECOVERY (最優先)' if self._recovery_active else '通常'}")

    def _on_mpc_gear(self, msg):
        self._mpc_gear = msg
        self._mpc_gear_t = self.get_clock().now()

    def _mpc_gear_fresh(self) -> bool:
        return (self._mpc_gear is not None and self._mpc_gear_t is not None
                and (self.get_clock().now() - self._mpc_gear_t).nanoseconds / 1e9 < 0.3)

    def _on_reverse(self, msg):
        self._reverse_until = self.get_clock().now() + rclpy.duration.Duration(seconds=0.5)

    def _reverse_active(self) -> bool:
        return (self._reverse_until is not None
                and self.get_clock().now() < self._reverse_until)

    def _fresh(self, t) -> bool:
        if t is None:
            return False
        return (self.get_clock().now() - t).nanoseconds / 1e9 < self._peer_stale_sec

    # ------------------------------------------------------------------
    def _tick(self):
        now = self.get_clock().now()
        dt = 0.0 if self._last_tick is None else \
            (now - self._last_tick).nanoseconds / 1e9
        self._last_tick = now

        target = 1.0 if self._use_mppi else 0.0
        if self._crossfade_sec > 1e-3 and dt > 0.0:
            step = dt / self._crossfade_sec
            self._blend += max(-step, min(step, target - self._blend))
        else:
            self._blend = target

        a, b = self._cmd_nmpc, self._cmd_mppi
        fresh_a, fresh_b = self._fresh(self._t_nmpc), self._fresh(self._t_mppi)

        # 【ギアの発行者はこのノードだけ・2026-08-02 実測で修正】
        # /control/command/gear_cmd を mpc_controller・simple_pure_pursuit・
        # このノードの3つが publish しており、DRIVE を出す2つに上書きされて
        # **後退ギアが入らなかった**。実測では復帰中の速度が最小 -0.20m/s
        # （AWSIM の後退上限は -1.39m/s）、負の時間 0〜7% で、ほぼ止まったまま
        # 12秒の上限を待っていた。「同じ決定を複数箇所が持つ」罠のギア版。
        # セレクタを使う構成では上流2つのギア発行を止めてある（suppress_gear）。
        if self._recovery_active and self._recovery_cmd is not None:
            self._pub.publish(self._recovery_cmd)
            if self._recovery_gear is not None:
                self._pub_gear.publish(self._recovery_gear)
            self._blend = 0.0
            return
        # 通常時は DRIVE を出し続ける（上流が出さなくなったぶんをここが担う）。
        # ただし mpc_controller が明示的にギアを要求しているならそれを尊重する
        # （脱出の後退。これが無いと DRIVE が REVERSE を潰す）。
        gear = GearCommand()
        gear.stamp = now.to_msg()
        mpc_reverse = False
        if self._mpc_gear_fresh():
            gear.command = self._mpc_gear.command
            mpc_reverse = (gear.command == GearCommand.REVERSE)
        else:
            gear.command = GearCommand.DRIVE
        self._pub_gear.publish(gear)

        # 復帰直後の落ち着き待ち。ここで渡すと乱れた姿勢のまま追従器が変わる。
        if (self._settle_until is not None and now < self._settle_until and fresh_a):
            self._blend = 0.0
            self._pub.publish(a)
            return

        # 後退脱出中はフェードを飛ばして NMPC を素通しする（混ぜると抜けられない）。
        # ⚠️ /control/mpc/reverse_request は **publisher が存在しない**（bt_navigator が
        #    出しているのは /control/mpc/escape_command）。名前の不一致でこの機構は
        #    一度も発火していなかった。中継されたギアが REVERSE であることで判定する。
        if (self._escape_owns() or self._reverse_active() or mpc_reverse) and fresh_a:
            self._blend = 0.0
            self._pub.publish(a)
            return

        # 片側しか生きていなければ、そちらをそのまま流す。混ぜると古い値が段差になる。
        if fresh_a and not fresh_b:
            self._pub.publish(a)
            self._blend = 0.0
            return
        if fresh_b and not fresh_a:
            self._pub.publish(b)
            self._blend = 1.0
            return
        if not fresh_a and not fresh_b:
            return          # どちらも来ていない。何も出さない（前段のフェイルセーフに任せる）

        w = self._blend
        msg = AckermannControlCommand()
        msg.stamp = now.to_msg()
        msg.lateral.stamp = msg.stamp
        msg.longitudinal.stamp = msg.stamp
        msg.lateral.steering_tire_angle = (
            (1.0 - w) * a.lateral.steering_tire_angle + w * b.lateral.steering_tire_angle)
        msg.lateral.steering_tire_rotation_rate = (
            (1.0 - w) * a.lateral.steering_tire_rotation_rate
            + w * b.lateral.steering_tire_rotation_rate)
        msg.longitudinal.speed = (
            (1.0 - w) * a.longitudinal.speed + w * b.longitudinal.speed)
        msg.longitudinal.acceleration = (
            (1.0 - w) * a.longitudinal.acceleration + w * b.longitudinal.acceleration)
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ControlSelector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
