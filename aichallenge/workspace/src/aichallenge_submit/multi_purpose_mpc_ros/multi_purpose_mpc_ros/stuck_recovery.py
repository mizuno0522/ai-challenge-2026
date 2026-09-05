"""スタックからの復帰を単独で担うノード（後退アーク＋前進アークの切り返し）。

なぜ独立させるのか
------------------
これまで復帰は bt_navigator（検知と操舵の決定）と mpc_controller（後退指令の代行）の
2ノードに分かれていた。MPC の spatial bicycle model は弧長でパラメータ化されていて
後退を表現できないため、bt_navigator が「後退したい」と要求し MPC が代行する、という
形になっていた。

この構造は **MPC を使わない構成では丸ごと消える**。実測(2026-08-01)で
`control_method=pure_pursuit` にすると、壁に当たった車がスタックから一切抜け出せなく
なった。Pure Pursuit は前方の注視点を追う幾何的な追従器で、後退の概念を持たない。

上位チームが例外なく `stuck_recovery_controller_node` を独立で持っているのはこのため
（1位・6位・別系統の全チームで確認）。復帰は**どの追従器を使っていても効かねばならず、
かつ他の誰よりも優先されねばならない**ので、出口の直前で割り込む独立ノードが正しい。

⚠️ 復帰を2箇所に持ってはいけない。1位のログには「MPPI内蔵の前進ピボットが外部の
後退と競合して楔を悪化させ、スタック88秒ループの一因になった」と明記されている。
このノードを使うときは MPC 側の後退代行を無効化すること（`use_internal_reverse:=false`）。

出力
----
`/control/recovery/control_cmd` と `/control/recovery/gear_cmd`、および
`/control/recovery/active`(Bool)。実際に車両へ出すのは control_selector で、
active が立っている間はクロスフェードを飛ばしてこのノードの指令を素通しさせる
（混ぜると後退指令が薄まって楔から抜けられない）。
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_planning_msgs.msg import Trajectory
from autoware_auto_vehicle_msgs.msg import GearCommand
from v2x_msgs.msg import V2XVehiclePositionArray
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class StuckRecovery(Node):
    def __init__(self):
        super().__init__("stuck_recovery")

        # --- 検知 ---
        # 「動きたいのに動けない」を見る。指令が出ていないだけの停止（信号待ちに相当）で
        # 発動すると、止まるべき場面で勝手に後退してしまう。
        self._stuck_speed = self.declare_parameter("stuck_speed", 0.5).value
        self._stuck_cmd_speed = self.declare_parameter("stuck_cmd_speed", 1.0).value
        self._stuck_duration = self.declare_parameter("stuck_duration", 1.5).value
        # 【一度も走り出していないうちは発動しない・2026-08-01 実測で追加】
        # スタート地点では追従器が即座に 9.6m/s を指令する一方、車はまだ止まっている。
        # 「動きたいのに動けない」の条件がそのまま成立するため、**スタートラインで
        # 後退を始める**（実測。繰り返すうちに車が回って逆走になった）。
        # bt_navigator の IsStuck にはスタート窓の保護があったが、独立ノードへ移す
        # ときに移植し忘れていた（後退の回頭量上限に続いて2件目）。
        # 一度この速度に達するまで武装しない＝「レースが始まって走れていた」ことを
        # 確認してから復帰を許す。時間ではなく速度で見るのは、グリッドで詰まって
        # 発進が遅れる場合に窓だけが先に開くのを避けるため。
        # レースが始まったことは AWSIM の状態から直接見る。速度だけを条件にすると、
        # グリッドで塞がれて発進できない場合に永久に武装せず、本当に必要なときに
        # 復帰が効かない。状態が取れないときの保険として速度も併用する。
        self._arm_speed = self.declare_parameter("arm_speed", 2.0).value
        self._armed = False
        self._race_started = False
        # 【スタートラインで後退させない・2026-08-10 実測で追加】
        # 上の arm_speed はまさにこれを防ぐための条件だったのに、`_race_started` を
        # OR で足したことで迂回されていた。/awsim/state が Start になった時点で武装し、
        # スタンディングスタートの車は 0.5m/s を超えるまで 1.5秒以上かかるので、
        # 「指令9.60・車速0.00」が stuck_duration を満たしてしまう。
        # 実測(run 20260810-231552, レース開始からの秒):
        #     +1s  指令9.60 車速0.00（通常の発進待ち）
        #     +2〜9s 復帰が作動 → 車速 -0.59m/s、起点から 1.02m **後退**
        #     +13s ようやく前向きに起点を通過 ＝ 約10秒の損失
        # ラップ1が上位との差の全部なので([[lap1_is_the_only_gap_left]])これは大きい。
        # 一度でも走れた後は従来どおり即座に検知する。まだ走っていない間だけ、
        # レース開始からこの時間は検知を待つ（グリッドで塞がれた場合も待つだけで、
        # 猶予が切れれば復帰は効く）。
        self._start_grace_sec = self.declare_parameter("start_grace_sec", 5.0).value
        self._race_start_time = None
        self._has_driven = False
        # 【前の車に詰まっているだけなら復帰しない・2026-08-02 実測で追加】
        # 検知条件「指令速度が高いのに車速がほぼ0」は、壁に楔状に嵌まった状態と
        # **前の車に塞がれて並んでいる状態**を区別できない。後者で後退しても
        # 相手はそこに居続けるので無意味で、順位も失う。
        # 実測(run 20260802-160334)では復帰9回のうち3回が s=32m・横-0.12m、
        # つまり参照線のど真ん中＝壁ではなく前走車に詰まっていた。
        # 元の bt_navigator の IsStuck は前方車の文脈を持っていたが、独立ノードへ
        # 移すときに落としていた（移植漏れの4件目）。
        self._block_ahead_m = self.declare_parameter("block_ahead_m", 6.0).value
        self._block_lat_m = self.declare_parameter("block_lat_m", 1.6).value
        self._rivals = []
        self._ego_vehicle_id_v2x = self.declare_parameter("ego_vehicle_id", "").value

        # --- 切り返し ---
        # 【後退は距離でしか短くできない・実測】AWSIM は後退速度を 1.39m/s で頭打ちに
        # するので、速度を上げても時間は縮まらない。距離だけが効く。
        # 【3.0 -> 5.0・2026-08-01 PP構成の実測】MPC 時代に決めた 3.0m は「抜けられる
        # 最短距離」として時間短縮のために選んだ値だったが、Pure Pursuit は壁へ深く
        # 刺さるため足りない。実測では1回の後退で抜け切れず切り返しが5〜6回に及んだ
        # （方位誤差 +1.79rad からの復帰など）。1回で抜けるほうが結局速い。
        self._reverse_speed = self.declare_parameter("reverse_speed", 1.5).value
        self._reverse_accel = self.declare_parameter("reverse_accel", 1.37).value
        self._reverse_max_distance = self.declare_parameter("reverse_max_distance", 5.0).value
        self._reverse_max_duration = self.declare_parameter("reverse_max_duration", 5.0).value
        self._forward_speed = self.declare_parameter("forward_speed", 2.0).value
        self._forward_max_duration = self.declare_parameter("forward_max_duration", 2.5).value
        # 前進フェーズでこれだけ進めていれば「抜けた」とみなす。時間だけで後退へ戻すと、
        # 停止から加速中の車を毎回引き戻して延々と切り返しを繰り返す（実測で22サイクル）。
        self._forward_progress = self.declare_parameter("forward_progress", 0.5).value
        # 3回で抜けないなら切り返しで解決する状況ではない。上限まで粘ると60秒溶ける。
        self._max_phases = self.declare_parameter("max_phases", 3).value
        self._cooldown = self.declare_parameter("cooldown", 2.0).value
        # 【どんな場合でも必ず終わる】相の上限だけだと、相が切り替わり続ける限り
        # 終わらない。全体の上限を別に置く。0 で無効。
        self._total_timeout = self.declare_parameter("total_timeout", 12.0).value
        # 【指令値より必ず下に置く・2026-08-02 単体試験で発見】
        # ここは前進フェーズの指令 forward_speed(2.0) と**同じ値**だった。車は指令速度へ
        # 漸近するだけなので `v >= 2.0` は原理的に成立せず、**復帰が終わらない**。
        # 実機で1回の復帰に30〜65秒かかっていたのはこれで、たまたま外乱で閾値を超えた
        # ときだけ「脱出できた」と出ていた。ハイブリッドが600秒で0.91〜2.70周しか
        # 走れなかった主因（停止48〜67%）。
        # 単体試験(scripts/recovery_isolated.py): 2.0 -> 5シナリオ全滅(最長90秒打ち切り)、
        #                                        1.5 -> 5/5成功・最長5.4秒。
        self._escape_speed = self.declare_parameter("escape_speed", 1.2).value

        # --- 操舵 ---
        # 【向きを最優先で戻す・実測】横ずれだけで舵を決めると、車が逆を向いた状態から
        # 復帰できない（横ずれが小さいと舵もほぼ0で、切り返しても向きが変わらない）。
        # 後退は操舵の効きが前進と逆（ヨーレート = v*tan(δ)/L で v<0）なので符号を反転する。
        self._steer_max = self.declare_parameter("steer_max", 0.45).value
        # 【1回の後退で回りすぎない・移植し忘れて逆走させた・2026-08-01】
        # 後退中のヨー変化は Δψ = s*tan(δ)/L。ホイールベース1.087mだと舵0.45rad のまま
        # 5m下がると約127度回り、前進フェーズでコースを逆向きに走り出す（実測）。
        # bt_navigator の EscapeManeuverAction には元々この保護があったが、独立ノードへ
        # 移すときに落としていた。回頭量がこれに達したら舵を0にして真っ直ぐ下がる。
        self._max_reverse_yaw = self.declare_parameter("max_reverse_yaw", 0.7).value
        self._heading_gain = self.declare_parameter("heading_gain", 1.0).value
        self._wheel_base = self.declare_parameter("wheel_base", 1.087).value
        self._gain = self.declare_parameter("steering_tire_angle_gain_var", 1.639).value
        self._rate = self.declare_parameter("control_rate", 30.0).value

        self._odom = None
        self._traj = None
        self._cmd_speed = 0.0          # 追従器が出している速度指令
        self._plan = None              # 追従対象の軌道（速度つき）
        self._plan_speed = 0.0         # 直近点の計画速度＝「計画は動けと言っている」
        self._plan_stamp = None
        # 計画がこの時間より古ければ無いものとして扱う（生成器が落ちた場合の保険）。
        self._plan_stale_sec = self.declare_parameter("plan_stale_sec", 1.0).value
        self._heading_err = 0.0
        self._active = False
        self._phase_reverse = True
        self._phase_started = None
        self._phase_xy = None
        self._phase_yaw = None
        self._phases = 0
        self._slow_since = None
        self._cooldown_until = None
        self._started_at = None

        self.create_subscription(
            Odometry, "/localization/kinematic_state", self._on_odom, 1)
        # 追従器の指令。「動きたいのに動けない」の判定に使う。セレクタの出口ではなく
        # 各追従器の出力を見ると構成に依存するので、最終出力を見る。
        self.create_subscription(
            AckermannControlCommand, "/control/command/control_cmd", self._on_cmd, 1)
        # 進行方向のズレは自分で計算する。bt_navigator に依存させると、
        # bt_navigator を使わない構成（PP + ラティス）で復帰が効かなくなる。
        # 生成器は BEST_EFFORT で出すので QoS を合わせる（既定の RELIABLE では1通も届かない）。
        traj_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                              history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(
            Trajectory, "/planning/scenario_planning/raw_trajectory",
            self._on_traj, traj_qos)
        # 【「動きたい」は指令ではなく計画から取る・2026-08-10 実測で修正】
        # 検知の wants_to_move は最終指令 /control/command/control_cmd を見ていたが、
        # **車が楔に嵌まると追従器自身が 0.00 を出す**ので、この条件は原理的に
        # 成立しない。run 20260810-231552 の実測（mcap をデコードして確認）:
        #     t= 29.1〜604.2 の 575.1秒、最終指令の speed は中央値も最大も 0.00
        #     同じ間 bt_navigator は v_traj=9.60 を出し続け、車は (89615.0, 43163.6)
        #     から動かず wall ペナルティ 276.7秒。復帰は t=9秒の1回しか発火していない
        #     （その時点ではまだ指令が出ていたため）
        # これは bt_navigator の IsStuck を独立ノードへ移すときの取りこぼしで、
        # 向こうは指令を一切見ず ego_speed と has_moved_ だけで判定している。
        # condition_nodes.cpp にも「追従は v_cmd=12.50m/s を計算 / それでも実際の
        # control_cmd は 93% が 0.00m/s」と実測が残っていた。
        # 追従対象の軌道の速度を見れば、どの追従器を使っていても同じ意味になる。
        self.create_subscription(
            Trajectory, "/planning/scenario_planning/trajectory",
            self._on_plan, traj_qos)
        self.create_subscription(
            Bool, "/control/recovery/enable", self._on_enable, 1)
        # AWSIM の走行状態。"Start"/"Running" 相当になるまでスタック検知そのものを
        # 行わない。スタート地点では追従器が即座に 9.6m/s を指令する一方で車はまだ
        # 止まっており、「動きたいのに動けない」がそのまま成立してしまうため。
        # 【★実機では /awsim を購読しない・2026-09-05】決勝案内の要件「提出コードは /awsim
        # 依存を持たない」に合わせ、mpc_controller / boost_supervisor と同じ流儀
        # （use_sim_time でガード）に揃えた。実機（use_sim_time=false）ではレース開始の
        # 検知を **速度による武装（arm_speed）** に一本化する — この保険は最初から
        # 実装されており（下の註釈: 「実際に走り出せば必ず武装する」）、/awsim/state は
        # 早く武装するための最適化にすぎない。
        if bool(self.get_parameter("use_sim_time").value):
            self.create_subscription(String, "/awsim/state", self._on_awsim_state, 1)
        else:
            self.get_logger().info("実機モード: /awsim/state を購読しない（速度で武装）")
        self.create_subscription(
            V2XVehiclePositionArray, "/v2x/vehicle_positions", self._on_v2x, 1)

        self._pub_cmd = self.create_publisher(
            AckermannControlCommand, "/control/recovery/control_cmd", 1)
        self._pub_gear = self.create_publisher(
            GearCommand, "/control/recovery/gear_cmd", 1)
        self._pub_active = self.create_publisher(Bool, "/control/recovery/active", 1)

        self._enabled = True
        self.create_timer(1.0 / max(self._rate, 1.0), self._tick)
        self.get_logger().info(
            f"stuck_recovery ready (後退{self._reverse_max_distance}m/"
            f"{self._reverse_max_duration}s, 切り返し上限{self._max_phases}回)")

    # ------------------------------------------------------------------
    def _on_odom(self, msg):
        self._odom = msg

    def _on_cmd(self, msg):
        self._cmd_speed = float(msg.longitudinal.speed)

    def _on_traj(self, msg):
        """最寄り点を1つ持っておく。方位誤差はここから毎tick計算する。"""
        self._traj = [(p.pose.position.x, p.pose.position.y) for p in msg.points] \
            if msg.points else None

    def _on_plan(self, msg):
        self._plan = [(p.pose.position.x, p.pose.position.y,
                       float(p.longitudinal_velocity_mps)) for p in msg.points] \
            if msg.points else None
        self._plan_stamp = self.get_clock().now()

    def _update_plan_speed(self, pose):
        """自車の直近の計画点が要求している速度。止まれと計画されているなら 0 になる。"""
        stale = (self._plan_stamp is None
                 or (self.get_clock().now() - self._plan_stamp).nanoseconds / 1e9
                 >= self._plan_stale_sec)
        if not self._plan or stale:
            self._plan_speed = 0.0
            return
        x, y = pose.position.x, pose.position.y
        best, bv = float("inf"), 0.0
        for px, py, pv in self._plan:
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best:
                best, bv = d, pv
        self._plan_speed = abs(bv)

    def _update_heading_error(self, pose):
        if not self._traj:
            return
        x, y = pose.position.x, pose.position.y
        best, bi = float("inf"), 0
        for i, (px, py) in enumerate(self._traj):
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best:
                best, bi = d, i
        n = len(self._traj)
        ax, ay = self._traj[bi]
        bx, by = self._traj[(bi + 1) % n]
        path_yaw = math.atan2(by - ay, bx - ax)
        e = _yaw(pose.orientation) - path_yaw
        self._heading_err = (e + math.pi) % (2 * math.pi) - math.pi

    def _on_enable(self, msg):
        self._enabled = bool(msg.data)

    def _on_v2x(self, msg):
        ego = None if self._odom is None else self._odom.pose.pose.position
        out = []
        for v in msg.vehicles:
            x, y = float(v.position.x), float(v.position.y)
            if self._ego_vehicle_id_v2x and v.vehicle_id == self._ego_vehicle_id_v2x:
                continue
            if (not self._ego_vehicle_id_v2x and ego is not None
                    and math.hypot(x - ego.x, y - ego.y) < 0.5):
                continue
            out.append((x, y))
        self._rivals = out

    def _blocked_by_rival(self, pose) -> bool:
        """前方の同一レーンに車が居るか。居るなら「詰まっている」ので後退しない。"""
        if not self._rivals:
            return False
        yaw = _yaw(pose.orientation)
        c, s_ = math.cos(yaw), math.sin(yaw)
        for rx, ry in self._rivals:
            dx, dy = rx - pose.position.x, ry - pose.position.y
            lon = c * dx + s_ * dy
            lat = -s_ * dx + c * dy
            if 0.0 < lon <= self._block_ahead_m and abs(lat) <= self._block_lat_m:
                return True
        return False

    def _on_awsim_state(self, msg):
        """レースが始まったか。Grounded/Ready の間は検知しない。

        autostart_orchestrator は "Grounded, Ready, Start" を開始条件として待ち、
        終了を "Finish" で判定している。ここでは「まだ走っていない」状態を列挙して
        除外する（未知の状態名が来たら走っているものとして扱う＝復帰を止めない側）。
        """
        # 【許可制にする・2026-08-02 実測で反転させた】当初は「未知の状態は走っている
        # ものとして扱う」拒否リスト方式にしたが、**Spawned が漏れて**いて、車が
        # 生成された直後（レース開始のずっと前）に武装してしまった。結果、指令速度
        # 9.6m/s・車速0 の待機状態が「スタック」と判定され、**最初の40秒が復帰に
        # 食われた**（12秒の上限で打ち切られては再発火、を3回）。
        # 未知の状態で誤って武装するより、武装が遅れるほうが害が小さい。
        # 速度による武装(arm_speed)が保険として残っているので、状態名が分からなくても
        # 実際に走り出せば必ず武装する。
        st = str(msg.data).strip()
        if st in ("Start", "Running", "Race", "Started"):
            if not self._race_started:
                self.get_logger().info(f"レース開始を検知（/awsim/state = {st}）")
                self._race_start_time = self.get_clock().now()
            self._race_started = True

    # ------------------------------------------------------------------
    def _detect(self, now, v) -> bool:
        """「動きたいのに動けていない」が stuck_duration 続いたか。"""
        # 指令か計画のどちらかが「動け」と言っていれば足りる。楔では指令が 0 に落ちる。
        wants_to_move = (self._cmd_speed >= self._stuck_cmd_speed
                         or self._plan_speed >= self._stuck_cmd_speed)
        not_moving = abs(v) < self._stuck_speed
        if not (wants_to_move and not_moving):
            self._slow_since = None
            return False
        if self._slow_since is None:
            self._slow_since = now
            return False
        return (now - self._slow_since).nanoseconds / 1e9 >= self._stuck_duration

    def _start(self, now, pose):
        self._active = True
        self._started_at = now
        self._phase_reverse = True
        self._phases = 0
        self._phase_started = now
        self._phase_xy = (pose.position.x, pose.position.y)
        self._phase_yaw = _yaw(pose.orientation)
        self._slow_since = None
        # 指令と計画を両方残す。楔では指令が 0 に落ちるので、どちらで検知できたのかが
        # 分からないと「効いているのか」を後から判定できない。
        self.get_logger().warn(
            f"復帰開始: 後退から（方位誤差 {self._heading_err:+.2f}rad, "
            f"指令={self._cmd_speed:.2f} 計画={self._plan_speed:.2f}m/s）")

    def _finish(self, now, why):
        self._active = False
        self._cooldown_until = now + rclpy.duration.Duration(seconds=self._cooldown)
        self.get_logger().warn(f"復帰終了: {why}（切り返し{self._phases}回）")

    # ------------------------------------------------------------------
    def _tick(self):
        if self._odom is None:
            return
        now = self.get_clock().now()
        pose = self._odom.pose.pose
        v = float(self._odom.twist.twist.linear.x)
        self._update_heading_error(pose)
        self._update_plan_speed(pose)

        if not self._armed and (self._race_started or abs(v) >= self._arm_speed):
            self._armed = True
            self.get_logger().info(
                "復帰を武装（{}）。以後スタックを監視する。".format(
                    "レース開始" if self._race_started
                    else f"{self._arm_speed:.1f}m/s に到達"))

        if abs(v) >= self._arm_speed:
            self._has_driven = True

        if not self._active:
            self._pub_active.publish(Bool(data=False))
            if not self._enabled or not self._armed:
                return
            # まだ一度も走れていないなら、発進の猶予が切れるまでは検知しない。
            # 開始時刻が取れていないときは猶予を課さない（塞がれて永久に武装しない、の裏返しで
            # 「永久に検知しない」を作らないため）。
            if (not self._has_driven and self._start_grace_sec > 0.0
                    and self._race_start_time is not None
                    and (now - self._race_start_time).nanoseconds / 1e9
                    < self._start_grace_sec):
                self._slow_since = None
                return
            if self._cooldown_until is not None and now < self._cooldown_until:
                return
            if self._detect(now, v):
                if self._blocked_by_rival(pose):
                    # 詰まっているだけ。後退しても相手はそこに居る。
                    self._slow_since = None
                    self.get_logger().info(
                        "前方に車が居るため復帰しない（詰まりであってスタックではない）",
                        throttle_duration_sec=3.0)
                    return
                self._start(now, pose)
            return

        elapsed = (now - self._phase_started).nanoseconds / 1e9
        moved = math.hypot(pose.position.x - self._phase_xy[0],
                           pose.position.y - self._phase_xy[1])

        # 抜けたか。前進中に十分な速度が出ていれば本当に抜けている。
        if not self._phase_reverse and abs(v) >= self._escape_speed:
            self._finish(now, "脱出できた")
            self._pub_active.publish(Bool(data=False))
            return
        total = (now - self._started_at).nanoseconds / 1e9 if self._started_at else 0.0
        if self._total_timeout > 0.0 and total >= self._total_timeout:
            self._finish(now, f"総時間上限{self._total_timeout:.0f}秒")
            self._pub_active.publish(Bool(data=False))
            return
        if self._phases >= self._max_phases:
            self._finish(now, "切り返し上限")
            self._pub_active.publish(Bool(data=False))
            return

        # 相の切り替え
        if self._phase_reverse:
            if elapsed >= self._reverse_max_duration or moved >= self._reverse_max_distance:
                self._phase_reverse = False
                self._phase_started = now
                self._phase_xy = (pose.position.x, pose.position.y)
                self._phase_yaw = _yaw(pose.orientation)
        else:
            if elapsed >= self._forward_max_duration:
                if moved < self._forward_progress:
                    self._phase_reverse = True     # まだ抜けていない。もう一度下がる
                    self._phases += 1
                self._phase_started = now
                self._phase_xy = (pose.position.x, pose.position.y)
                self._phase_yaw = _yaw(pose.orientation)

        # 操舵。後退は効きが逆（ヨーレート = v*tan(δ)/L で v<0）なので反転する。
        # |方位誤差| > 90度なら舵は飽和し、後退＋前進の繰り返しが自然と切り返しになる。
        #
        # 【符号が逆だった・2026-08-10 実測とBTとの突き合わせで修正】
        # _heading_err は「自車が参照線からどれだけ左を向いているか」(ego_yaw - path_yaw)。
        # 元のコードは前進で steer = +heading_err、つまり**さらに左へ**切っていた。
        # 検証1（scripts/recovery_isolated.py を拡張して脱出宣言時の方位誤差を測定）:
        #     現行 +10°→+52°, +30°→+72°, +60°→+106°, +85°→+130°, +103°→+138°
        #     反転 +10°→ +0°, +30°→ +0°, +60°→ +18°, +85°→ +43°, +103°→ +61°
        #   現行は5シナリオ全部で「始めたときより曲がって」終わる。所要時間は反転側が同等以下。
        # 検証2（bt_navigator の実績実装との突き合わせ）: あちらの ego_heading_error は
        #   path_yaw - ego_yaw と**定義が逆**で、後退の舵は -kHeadingRecoverGain*e_psi。
        #   こちらの記法に直すと +gain*_heading_err で、元のコードとは符号が反対だった。
        # 実レース(run 20260810-235759)では復帰が25回連発し、開始時の方位誤差が
        # ±1.4 → ±2.5 → ±3.0rad と発散していた（＝その場で回っていた）。
        fwd_equiv = -self._heading_gain * self._heading_err
        steer = fwd_equiv if not self._phase_reverse else -fwd_equiv
        steer = max(-self._steer_max, min(self._steer_max, steer))
        # この相で既に回った量が上限に達していたら舵を抜く（真っ直ぐ下がる）。
        if self._phase_yaw is not None:
            turned = abs((_yaw(pose.orientation) - self._phase_yaw + math.pi)
                         % (2 * math.pi) - math.pi)
            if turned >= self._max_reverse_yaw:
                steer = 0.0

        cmd = AckermannControlCommand()
        stamp = now.to_msg()
        cmd.stamp = stamp
        cmd.lateral.stamp = stamp
        cmd.longitudinal.stamp = stamp
        # 【割る→掛ける・2026-08-20 実ログで修正】規約は「ワイヤ = 望むタイヤ角 × gain」
        # （simple_pure_pursuit.cpp:310 / mpc_controller.py:1148）。ここは mppi_controller と
        # 同じ取り違えをしており、実測の実現率0.515と合わせると steer の **0.314倍**しか
        # 出ていなかった。⚠️「欠陥4件を直しても3本とも0周」はこれが効いている可能性が高い
        # （[[stuck_recovery_node_is_not_viable_yet]]）。舵が3分の1では向きが直らない。
        cmd.lateral.steering_tire_angle = float(steer * self._gain)
        # 【向きは速度の符号ではなくギアで決まる・実測】AWSIM は
        # REVERSE ギア + **正の** speed/acceleration で後退する。負の速度指令は
        # どちらのギアでも何も起きない。
        cmd.longitudinal.speed = float(
            self._reverse_speed if self._phase_reverse else self._forward_speed)
        cmd.longitudinal.acceleration = float(self._reverse_accel)
        self._pub_cmd.publish(cmd)

        gear = GearCommand()
        gear.stamp = stamp
        gear.command = GearCommand.REVERSE if self._phase_reverse else GearCommand.DRIVE
        self._pub_gear.publish(gear)
        self._pub_active.publish(Bool(data=True))


def main(args=None):
    rclpy.init(args=args)
    node = StuckRecovery()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
