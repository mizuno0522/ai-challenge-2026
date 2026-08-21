#!/usr/bin/env python3

import yaml
from typing import List, Tuple, Optional, NamedTuple
import dataclasses
import math
from scipy import sparse
from scipy.sparse import dia_matrix
import numpy as np
import copy
import os
import shutil
from datetime import datetime

# ROS 2
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import Empty, Bool, Float32, Float32MultiArray, Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Pose2D, Point, Vector3
from std_msgs.msg import ColorRGBA

from rcl_interfaces.msg import SetParametersResult

# autoware
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_planning_msgs.msg import Trajectory
from autoware_auto_vehicle_msgs.msg import GearCommand
from v2x_msgs.msg import V2XVehiclePositionArray
from multi_purpose_mpc_ros.v2x_vehicle_tracker import (
    V2XVehicleTracker,
    predictions_to_obstacles,
)

# Multi_Purpose_MPC
from multi_purpose_mpc_ros.core.map import Obstacle
from multi_purpose_mpc_ros.core.reference_path import ReferencePath
from multi_purpose_mpc_ros.core.spatial_bicycle_models import BicycleModel
from multi_purpose_mpc_ros.core.MPC import MPC
from multi_purpose_mpc_ros.core.utils import load_waypoints, kmh_to_m_per_sec

# Project
from multi_purpose_mpc_ros.common import convert_to_namedtuple, file_exists, build_map_and_reference_path
from multi_purpose_mpc_ros.simulation_logger import SimulationLogger
from multi_purpose_mpc_ros.obstacle_manager import ObstacleManager
from multi_purpose_mpc_ros.exexution_stats import ExecutionStats
from multi_purpose_mpc_ros_msgs.msg import AckermannControlBoostCommand
from multi_purpose_mpc_ros.tools.reference_velocity_configulator import ReferenceVelocityConfigulator


# 低速時の外側寄せ: ROS パラメータ名 -> MPC.update_low_speed_widen() の引数名
WIDEN_PARAMS = {
    "low_speed_widen": "widen",
    "widen_v_lo": "v_lo",
    "widen_v_hi": "v_hi",
    "widen_kappa_th": "kappa_th",
}

# 横方向の探索幅の制限: ROS パラメータ名 -> MPC.update_search_band() の引数名
SEARCH_BAND_PARAMS = {
    "search_band": "band",
    "search_band_min_width": "min_width",
}

RED = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
YELLOW = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
CYAN = ColorRGBA(r=0.0, g=156.0 / 255.0, b=209.0 / 255.0, a=1.0)

def array_to_ackermann_control_command(stamp, u: np.ndarray, acc: float) -> AckermannControlCommand:
    msg = AckermannControlCommand()
    msg.stamp = stamp
    msg.lateral.stamp = stamp
    msg.lateral.steering_tire_angle = u[1]
    msg.lateral.steering_tire_rotation_rate = 2.0
    msg.longitudinal.stamp = stamp
    msg.longitudinal.speed = u[0]
    msg.longitudinal.acceleration = acc
    return msg

def yaw_from_quaternion(q: Quaternion):
    sqx = q.x * q.x
    sqy = q.y * q.y
    sqz = q.z * q.z
    sqw = q.w * q.w

    # Cases derived from https://orbitalstation.wordpress.com/tag/quaternion/
    sarg = -2 * (q.x*q.z - q.w*q.y) / (sqx + sqy + sqz + sqw) # normalization added from urdfom_headers

    if sarg <= -0.99999:
        yaw = -2. * np.arctan2(q.y, q.x)
    elif sarg >= 0.99999:
        yaw = 2. * np.arctan2(q.y, q.x)
    else:
        yaw = np.arctan2(2. * (q.x*q.y + q.w*q.z), sqw + sqx - sqy - sqz)

    return yaw

def odom_to_pose_2d(odom: Odometry) -> Pose2D:
    pose = Pose2D()
    pose.x = odom.pose.pose.position.x
    pose.y = odom.pose.pose.position.y
    pose.theta = yaw_from_quaternion(odom.pose.pose.orientation)

    return pose

@dataclasses.dataclass
class MPCConfig:
    N: int
    Q: dia_matrix
    R: dia_matrix
    QN: dia_matrix
    v_max: float
    a_min: float
    a_max: float
    ay_max: float
    delta_max: float
    steer_rate_max: float
    control_rate: float
    steering_tire_angle_gain_var: float
    accel_low_pass_gain: float
    steer_low_pass_gain: float
    wp_id_offset: int
    use_max_kappa_pred: bool


class MPCController(Node):

    PKG_PATH: str = get_package_share_directory('multi_purpose_mpc_ros') + "/"
    MAX_LAPS = 10000
    BUG_VEL = 40.0 # km/h

    SHOW_PLOT_ANIMATION = False
    PLOT_RESULTS = False
    ANIMATION_INTERVAL = 20

    KP = 100.0

    # Reverse escape limits. Deliberately conservative: this drives the car blind
    # (no MPC, no path following, nothing watching what is behind), so it is bounded
    # by all three of speed, distance and time, plus a cooldown so a car that is truly
    # wedged cannot sit there shuffling back and forth for the whole race.
    # 【2026-07-28 実測で見直し】後退がほとんど効いていなかった。ログ上の実績は
    # travelled=0.50〜1.12m（多くは0.6〜0.8m）で、REVERSE_MAX_DISTANCE(2.0m)には一度も
    # 到達せず、終了理由は全て "request released"。つまり距離ではなく時間で打ち切られていた。
    # 原因は (a) bt_navigator の escape_reverse_sec が 1.0秒と短く、(b) a_max=1.0m/s^2 が
    # 弱いため停止状態から1秒では 0.5m しか下がれない、の組み合わせ。直後の前進フェーズは
    # 実測 0.00〜0.03m しか進まず元の位置へ嵌まり直していた。
    # 速度と時間上限を上げ、壁から確実に離れる距離（=距離上限側）で終わるようにする。
    REVERSE_SPEED = 1.5        # m/s, magnitude (the REVERSE gear gives the direction)
    REVERSE_ACCEL = 1.37       # m/s^2, magnitude (vehicle.yaml の maxAcceleration と同値)
    # 【2026-07-29 実測でさらに見直し】上限2.0mでは壁から抜けきれず、同じ場所で
    # 後退→前進→また壁、を繰り返していた。この日のログでは後退フェーズの終了理由が
    # すべて "distance limit (2.0m)"（elapsed=2.3s）で、時間ではなく距離で頭打ちに
    # なっていたので、距離側を倍にする。2.3s で 2.0m 下がれていたので 4.0m には
    # 約4.5s かかる。時間上限と bt_navigator の escape_reverse_sec も一緒に伸ばさないと
    # 途中で "request released" / "time limit" に切られて意味が無い（3つはセット）。
    # 【2026-07-30 実測で短縮】後退にかかる時間を詰めた。まず速度側は打ち手が無い:
    # reverse_speed を 1.5 / 3.0 / 5.0、reverse_accel を 1.37 / 3.0 / 10.0 と振っても
    # 実測ピークは全ケースで 1.38〜1.39m/s に張り付いた（= 5km/h ちょうど）。AWSIM 側の
    # 後退速度上限で、vehicle.yaml にも露出していない。よって所要時間は距離でしか
    # 縮まらない（立ち上がり約2.3sで1.6m、以後 0.72s/m）。
    # 壁に嵌めての実測（debug_force_offset=3.0 で壁へ寄せ、スタック検知から計測）:
    #   4.0m: 後退3.9s / スタック検知1回で脱出
    #   3.0m: 後退2.9s / スタック検知1回で脱出   ← 採用
    #   2.5m: 後退2.9s だがスタック検知2回。抜けきれず嵌まり直す（2.0mが駄目だった件と同じ）
    # 3.0m が「1回で抜ける」下限。ここを削るなら必ず壁ハーネスで再測すること。
    REVERSE_MAX_DISTANCE = 3.0  # m
    # 距離側で終わらせるための上限。上の実測で3.0mに2.9sなので余裕を0.6sだけ持たせる。
    # ここを詰めすぎると距離ではなく時間で打ち切られ、後退が足りずに嵌まり直す。
    REVERSE_MAX_DURATION = 3.5  # s（racing.yaml の escape_reverse_sec=3.0 を途中で切らない長さ）
    # Forward half of the escape: the productive direction, so a longer leash.
    ESCAPE_FWD_SPEED = 2.0        # m/s magnitude (~7km/h)
    ESCAPE_FWD_MAX_DISTANCE = 8.0 # m
    ESCAPE_FWD_MAX_DURATION = 4.0 # s
    # 【前後を切り替える前に、最低これだけ動く・2026-08-04】
    # bt_navigator は前進/後退を同じトピックで交互に出すので、こちらは指示どおりに
    # 何度でも反転していた。負けたレース(25)の最後の125秒を測ると:
    #   ・前後の入れ替え 26回、1フェーズの継続は **中央 0.60秒 / 0.21m**
    #     （62%が1秒未満、77%が0.5m未満で反転）
    #   ・走行距離 88.8m に対し **正味の移動は 4.2m**
    #   ・前進フェーズ開始時の最寄り他車は中央36.2m、壁まで0.6m未満は7%
    #     ＝他車にも壁にも塞がれておらず、空いている場所でその場で揺れていた
    # AWSIM の後退はギア切替を伴うので、0.6秒ごとの反転はギアを切り替え続けるだけで
    # 速度が乗らない。どちらかに「動ききる」まで反転を保留する。
    # ⚠️ 両方を満たさない限り保留する（時間 **かつ** 距離）。距離だけにすると、
    # 本当に閊えていて1cmも動けない場面で永久に反転できなくなる。
    ESCAPE_MIN_PHASE_SEC = 1.5    # s
    ESCAPE_MIN_PHASE_M = 1.0      # m
    # 【前進相は「実際に前へ出てから」数える・2026-08-11 race88(敗北)の実測で追加】
    # 後退から前進へ切り替えた瞬間、車はまだ -1.38m/s（AWSIM の後退上限）で下がって
    # いる。a_max=1.37m/s^2 では速度が 0 になるまでに約1.0秒かかるので、
    # bt_navigator の前進相 2.5秒のうち実際に前へ進めるのは1.4秒しかない。
    # 実測(autoware(88).log t=218.33→220.84):
    #     Escape phase switched FWD->REV (elapsed=2.5s, travelled=**0.08m**, peak=1.38m/s)
    #     前進相の実車速が負だったサンプル 53/123 (43% ≒ 1.08秒)
    #     peak=1.38 は abs() で測った**後退の**速度。前進なら 1.39 を超えられる
    # 一方で後退相は 3.9秒で 4.26m ちゃんと下がれている。**動けないのは前進側だけ**で、
    # その結果「14秒かけて正味4.80m」＝後退ぶんしか稼げず 🏳️諦める に落ちていた
    # （race88 は9回検知して6回諦め）。[[stuck_escape_rocks_in_place]] の再発。
    # ⚠️ 上の ESCAPE_MIN_PHASE_* のガードは held = (時間 and 距離) の **AND** なので、
    #    「時間だけ使い切って何も進んでいない相」は保持されない。前進相はまさにこれ。
    # 前へ出るまでは相が始まっていないものとして起点を送る。0 で無効（従来動作）。
    #
    # 【❌ 実測で退行。既定オフに戻した・2026-08-11】
    # 狙った機構そのものは効いた（前進相の正味 0.08〜0.58m -> 1.00〜1.16m）。
    # ところが**前進相ごとに最大1.5秒の待ちが増える**ので、脱出の12秒予算に入る
    # 切り返しの回数が減り、脱出全体はかえって悪化する。
    #   ローカル2台A/B: 12秒で稼げた正味 中央 2.9m -> 1.8m
    #   クラウド        race88(OFF) 6.37周/v<0.5 18.1%/検知11・諦め 9
    #                   race89(ON)  3.27周/v<0.5 35.2%/検知23・諦め18
    # 「1相あたりの前進」を最大化しても「単位時間あたりの脱出」は改善しない、という
    # 教訓ごと残す。再挑戦するなら待ち時間を短く(<=0.7s)して同じ2指標で測ること。
    ESCAPE_FWD_LAUNCH_MAX_SEC = 0.0   # s。0 で無効。1.5 は退行したので既定に戻さないこと
    ESCAPE_FWD_LAUNCH_MPS = 0.05      # m/s。これを超えたら「前へ出た」
    # 【失敗を重ねたら遠くまで下がる・2026-08-05】
    # bt_navigator 側は失敗回数で後退時間を最大2.5倍に伸ばしているが、こちらの上限が
    # 固定(3.0m/3.5s)なので **エスカレーションが1回目から潰されていた**。実測でも
    # 後退距離が3.0mを超えた記録は race25 で1回、race26 で0回しかない。
    # 舵で向きを変えるのは逆走やスタック地獄の原因になるので（racing.yaml の
    # reverse_steer_max を 0.45→0.15 に絞った）、向きではなく距離で稼ぐ。
    # 連続して脱出に入るたびに上限を伸ばし、間が空いたらリセットする。
    # ⚠️ REVERSE_DIST_ESCALATE = 0 なら従来と完全に同一（既定は有効）。
    REVERSE_DIST_ESCALATE = 0.6       # 1回失敗するごとに上限を +60%
    # 【9.0 から 5.0 へ・2026-08-05】遠くまで下がるほど回頭が戻ってくる。
    # Δψ = s·tan(δ)/L なので、絞ったあとの舵 0.15rad でも
    #   3.0m→24度 / 4.8m→38度 / 6.6m→53度 / 9.0m→72度
    # と増える。回頭の上限(kMaxReverseYaw=40度)が実測で効いていない
    # （race24:45 / race25:70 / race26:170 / race27:58 度）状況では、
    # 距離を伸ばすほど逆走に近づく。5.0m なら 0.15rad で約40度に収まる。
    REVERSE_DIST_CAP = 5.0            # m。これ以上は下がらない
    REVERSE_STREAK_RESET_SEC = 20.0   # 前回の脱出からこれ以上空いたら数え直す

    # 【車体基準の空きを配る・2026-08-04】
    # bt_navigator が脱出方向を決めるのに使っている「左の空き/右の空き」は
    #   room_left = (corridor_ub - margin) - ego_lat
    # で、参照線基準・先読み窓の最小値・固定マージン引き、かつ **自車の向きを見ていない**。
    # レース25の脱出中87件を占有格子の実測と比べたところ:
    #   信じた値 左 -0.19m / 右 1.56m   実測 左 8.00m(上限) / 右 5.60m
    #   物理的に広い側を当てられたのは **47%(41/87)** ＝コイン投げと同じ
    # 占有格子は他車も add_obstacles で焼き込まれているので、車体から放射状にレイを
    # 飛ばせば「壁と車を含む、いまここの空き」がそのまま出る。測るのはこちら、
    # 使うかどうかは bt_navigator が決める（判断を二重に持たないため）。
    FREE_SPACE_ANGLES_DEG = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
    FREE_SPACE_MAX_M = 8.0
    FREE_SPACE_STEP_M = 0.05
    FREE_SPACE_EVERY_N = 4        # 制御周期を削らないよう間引く（40Hz なら 10Hz）
    # bt_navigator alternates reverse / forward to rock the car free, so the cooldown
    # only needs to stop gear thrash -- it must stay well below its forward_sec (2.5s)
    # or it would refuse every second half of the cycle and the car stays wedged.
    # 【2026-07-30 実測で短縮】1.0s は丸ごと停車したままの死に時間だった（実測: 後退終了
    # 221.29 → 前進開始 222.32 のあいだ車は動いていない）。用途はギアのバタつき防止だけ
    # なので、40Hz の制御周期でギア指令が確実に1回通る 0.3s で足りる。
    REVERSE_COOLDOWN = 0.3      # s before another reverse may start
    REVERSE_REQUEST_TIMEOUT = 0.5  # s without a fresh request -> stop reversing

    def __init__(self, config_path: str, ref_vel_config_path: Optional[str]) -> None:
        super().__init__("mpc_controller") # type: ignore

        # declare parameters
        self.declare_parameter("use_boost_acceleration", False)
        self.declare_parameter("use_obstacle_avoidance", False)
        # 【free_space 用の焼き込み・2026-08-07】他車を占有格子へ焼くかどうか。
        # コリドーはもう格子を見ないので、これは /localization/free_space の中身だけを
        # 決める。既定 False（＝壁のみ）。V2Xメッセージあたり 2.14ms かかるうえ、
        # 受け手の bt_navigator は use_measured_free_space が既定 0.0 で使っていない。
        # 詳細は _update_obstacles() の docstring。**bt_navigator 側と対で上げること。**
        self.declare_parameter("free_space_includes_rivals", False)
        self.declare_parameter("use_stats", False)

        # get parameters
        self.use_sim_time = self.get_parameter("use_sim_time").get_parameter_value().bool_value
        self.USE_BUG_ACC = self.get_parameter("use_boost_acceleration").get_parameter_value().bool_value
        self.USE_OBSTACLE_AVOIDANCE = self.get_parameter("use_obstacle_avoidance").get_parameter_value().bool_value
        self.FREE_SPACE_INCLUDES_RIVALS = self.get_parameter(
            "free_space_includes_rivals").get_parameter_value().bool_value
        self.use_stats = self.get_parameter("use_stats").get_parameter_value().bool_value

        self._config_path = config_path
        self._ref_vel_config_path: Optional[str] = ref_vel_config_path
        self._cfg = self._load_config()
        self._odom: Optional[Odometry] = None
        self._enable_control = True
        # 直近の有限な制御指令。NaN が届いたときはこれを維持する
        # （_create_ackerman_control_command 参照）。
        self._initialize()
        self._last_finite_cmd = (0.0, 0.0)
        # 相手の予測誤差[m]（指数移動平均）と、その前回予測。
        # コリドー違反の代償を「相手の読めなさ」に連動させるために使う。
        self._rival_pred_err = 0.0
        self._last_pred = None
        # 宣言前に _v2x_callback が走っても落ちないよう、既定値をここで持たせる
        # （実際の値は declatre_parameters() が seed する）。
        self._slack_base_weight = 0.0
        self._slack_err_gain = 2.0
        # 予測の的中を測る先読み時間[s]。V2X の配信周期に合わせる。
        self._pred_check_dt = 0.2
        # 追い越しモードの状態と、復帰用に退避した平常時の値
        self._overtake_active = False
        self._normal_mode_values = None
        self._setup_parameters_callback()
        self._setup_pub_sub()

        if self.use_sim_time:
            self.get_logger().warn("------------------------------------")
            self.get_logger().warn("use_sim_time is enabled!")
            self.get_logger().warn("------------------------------------")
        if self.USE_BUG_ACC:
            self.get_logger().warn("------------------------------------")
            self.get_logger().warn("USE_BUG_ACC is enabled!")
            self.get_logger().warn("------------------------------------")
        if self.USE_OBSTACLE_AVOIDANCE:
            self.get_logger().warn("------------------------------------")
            self.get_logger().warn("USE_OBSTACLE_AVOIDANCE is enabled!")
            self.get_logger().warn("------------------------------------")

    def _load_config(self) -> NamedTuple:

        # logging content
        with open(self._config_path, "r") as f:
            config_content = f.read()
            self.get_logger().info(
                "\n" +
                "----- config.yaml -----\n"+
                config_content + "\n" +
                "-----------------------")

        if self._ref_vel_config_path is not None:
            with open(self._ref_vel_config_path, "r") as f:
                ref_vel_config_content = f.read()
                self.get_logger().info(
                    "\n" +
                    "----- ref_vel.yaml -----\n"+
                    ref_vel_config_content + "\n" +
                    "-----------------------")

        with open(self._config_path, "r") as f:
            cfg: NamedTuple = convert_to_namedtuple(yaml.safe_load(f)) # type: ignore

        # Check if the files exist
        mandatory_files = [cfg.map.yaml_path, cfg.waypoints.csv_path] # type: ignore
        for file_path in mandatory_files:
            file_exists(self.in_pkg_share(file_path))
        return cfg

    def _create_reference_path_from_autoware_trajectory(self, trajectory: Trajectory) -> Optional[ReferencePath]:
        wp_x = [0] * len(trajectory.points)
        wp_y = [0] * len(trajectory.points)
        for i, p in enumerate(trajectory.points):
            wp_x[i] = p.pose.position.x
            wp_y[i] = p.pose.position.y

        cfg_ref_path = self._cfg.reference_path # type: ignore
        # This runs repeatedly while driving, and the occupancy-grid width computation
        # inside ReferencePath costs ~247ms per call, which alone drops the control loop
        # to ~6.6Hz. Borrow the bounds measured once on the CSV path instead: the walls
        # are static, so they only need shifting by this path's lateral offset. Dropping
        # the bounds entirely is not an option -- they bind at 100% of waypoints here.
        reference_path = ReferencePath(
            self._map,
            wp_x,
            wp_y,
            cfg_ref_path.resolution,
            cfg_ref_path.smoothing_distance,
            cfg_ref_path.max_width,
            cfg_ref_path.circular,
            width_source=self._width_reference_path)

        mpc_config = self._mpc_cfg
        speed_profile_constraints = {
            "a_min": mpc_config.a_min, "a_max": mpc_config.a_max,
            "v_min": 0.0, "v_max": mpc_config.v_max, "ay_max": mpc_config.ay_max}

        if not reference_path.compute_speed_profile(speed_profile_constraints):
            return None

        return reference_path

    def _setup_parameters_callback(self) -> None:
        def declatre_parameters():
            cfg_mpc = self._cfg.mpc
            self.declare_parameter("v_max", cfg_mpc.v_max)
            self.declare_parameter("steering_tire_angle_gain_var", cfg_mpc.steering_tire_angle_gain_var)
            self.declare_parameter("Q0", cfg_mpc.Q[0])
            self.declare_parameter("Q1", cfg_mpc.Q[1])
            self.declare_parameter("Q2", cfg_mpc.Q[2])
            # Heading weight used while bt_navigator is commanding a full lateral offset,
            # and the offset at which that value is reached. See _applied_offset_callback.
            # Set q_psi_offset equal to Q1 to disable the schedule entirely.
            self.declare_parameter("q_psi_offset", 1000000.0)
            self.declare_parameter("offset_full_scale", 1.0)
            # NOTE: _initialize() runs BEFORE this function, so the schedule's cached
            # copies have to be seeded here -- reading them over there raises
            # ParameterNotDeclaredException and kills the node at startup.
            self._q_psi_offset = float(self.get_parameter("q_psi_offset").value)
            self._offset_full_scale = float(self.get_parameter("offset_full_scale").value)
            self.declare_parameter("R0", cfg_mpc.R[0])
            self.declare_parameter("R1", cfg_mpc.R[1])
            self.declare_parameter("QN0", cfg_mpc.QN[0])
            self.declare_parameter("QN1", cfg_mpc.QN[1])
            self.declare_parameter("QN2", cfg_mpc.QN[2])

            mpc_cfg = self._mpc_cfg
            self.declare_parameter("ay_max", mpc_cfg.ay_max)
            self.declare_parameter("a_min", mpc_cfg.a_min)
            self.declare_parameter("a_max", mpc_cfg.a_max)
            # 0.0 = 無効（従来どおり wp_id_offset の固定値）。AWSIMの vehicle.yaml は
            # steerDelayTime: 0.1 を公称しているので、そのあたりから試す。
            self.declare_parameter("steer_delay_time", 0.0)
            # 横偏差の追従目標。0.0=参照線 / 1.0=走路中心（旧挙動）。
            # 詳細は core/MPC.py の _init_problem() 内 xr[e_y] のコメント。
            self.declare_parameter(
                "e_y_center_blend", float(getattr(mpc_cfg, "e_y_center_blend", 1.0)))
            # 【低速時の外側寄せ・2026-08-04】コーナーで壁に近づくのは低速のときだけ、
            # かつ必ずイン側という実測（最新レース6周で T1〜T8 の最接近が全部イン、
            # 0.57〜1.08m、そのときの速度 1.26〜3.52m/s）に対する対処。
            # 0.0 = 無効（既定）。詳細は core/MPC.py の "低速時の外側寄せ"。
            self.declare_parameter(
                "low_speed_widen", float(getattr(mpc_cfg, "low_speed_widen", 0.0)))
            self.declare_parameter(
                "widen_v_lo", float(getattr(mpc_cfg, "widen_v_lo", 2.0)))
            self.declare_parameter(
                "widen_v_hi", float(getattr(mpc_cfg, "widen_v_hi", 5.0)))
            self.declare_parameter(
                "widen_kappa_th", float(getattr(mpc_cfg, "widen_kappa_th", 0.06)))
            # 【探索幅の制限（ギャップ追従）・2026-08-07】横方向の探索を、いまの e_y を
            # 中心にした ±search_band[m] に閉じ込める。0.0 = 無効（既定）。
            # 詳細は core/MPC.py の "探索幅の制限（ギャップ追従）"。
            self.declare_parameter(
                "search_band", float(getattr(mpc_cfg, "search_band", 0.0)))
            self.declare_parameter(
                "search_band_min_width",
                float(getattr(mpc_cfg, "search_band_min_width", 0.2)))
            # 【他車の縁だけ余裕を絞る・2026-08-07】隙間の縁が他車由来のときに
            # safety_margin へ掛ける倍率。1.0 = 無効（既定、従来と完全に同一）。
            # 詳細は core/reference_path.py の subtract_obstacles()。
            self.declare_parameter(
                "rival_margin_scale", float(getattr(mpc_cfg, "rival_margin_scale", 1.0)))
            # ⚠️ ここで self._mpc を触ってはいけない。この関数は __init__ の早い段階で
            # 走り、_mpc が作られるのはもっと後（create_mpc）。seed は create_mpc 側で行う。
            # 【追い越しモード・2026-08-02】
            # MPC は横方向の追従目標がコリドー(壁)の中点なので、追い越しで経路を横へ
            # ずらしても目標が動かず、**車線中央へ戻ろうとして詰まる**（MPC.py:272。
            # 指令オフセットが代数的に相殺されることを実測済み: 軌道の比率1.00に対し
            # 車の比率0.06）。
            # ⚠️ これを **常時** 0.0 にする版は実測で失敗している（壁ペナルティ 4→19件）。
            # 清走は現状で6周完走・ペナルティ2〜11件と機能しているので触らず、
            # **追い越し中だけ**切り替える。既定は無効（ship する構成を変えない）。
            self.declare_parameter("overtake_mode", False)
            # 追い越し中の横方向の追従目標。0.0 = publish された追い越し軌道に素直に従う
            self.declare_parameter("overtake_e_y_blend", 0.0)
            # 追い越し中は壁までの安全余裕を絞る（lateral boundary を広げるのと等価）
            self.declare_parameter("overtake_safety_margin_scale", 0.7)
            # 追い越し中は横偏差の追従コストを強める（目標軌道追従コストを強める）
            self.declare_parameter("overtake_q_e_y_scale", 2.0)
            # 追い越し対象の仮想サイズ（V2X 由来の障害物半径）を絞る
            self.declare_parameter("overtake_v2x_radius_scale", 0.8)
            # 追い越し中の速度上限の倍率（1.0 で据え置き）
            self.declare_parameter("overtake_v_max_scale", 1.0)
            # 【スラック・2026-08-03】コリドー違反の基準代償。0 で無効（既定）。
            # 実際の重みは相手の予測誤差に比例して増える（_v2x_callback 参照）。
            self.declare_parameter("slack_weight", 0.0)
            # 予測誤差1mあたり代償を何倍にするか。
            self.declare_parameter("slack_err_gain", 2.0)
            self.declare_parameter("slack_hard_extra", 0.6)
            self.declare_parameter("slack_max", 0.6)
            # ⚠️ 読み出しは必ずここで行う。_initialize() 側で読むと宣言前になり
            # ParameterNotDeclaredException でノードが落ちる（q_psi_offset と同じ）。
            self._slack_base_weight = float(self.get_parameter("slack_weight").value)
            self._slack_err_gain = float(self.get_parameter("slack_err_gain").value)
            self._mpc.update_slack_weight(
                self._slack_base_weight,
                float(self.get_parameter("slack_hard_extra").value),
                float(self.get_parameter("slack_max").value))
            # 操舵まわりも走行中に振れるようにする（2026-07-28 追加）。どちらも
            # MPC 側は毎tick読み直す（_init_problem が input_constraints を、
            # get_control が max_steering_rate を都度参照する）ので即座に反映される。
            # AWSIM の vehicle.yaml 実測値: maxSteerRate 80deg/s = 1.40rad/s,
            # maxSteerAngle 30deg。現状の 0.7rad/s / 32deg はそれぞれ「半分しか使って
            # いない」「車両側でクランプされる」状態。
            self.declare_parameter("steer_rate_max", cfg_mpc.steer_rate_max)
            self.declare_parameter("delta_max_deg", cfg_mpc.delta_max_deg)
            # ホライズン長。resolution=0.6m なので N=20 は 12m 先まで見ている。
            # 【注意】use_max_kappa_pred=true のとき vmax_dyn は「ホライズン全体の最悪曲率」
            # で決まるため、N を伸ばすほど遠くのカーブに引っ張られて保守的＝遅くなりうる。
            # 一方 QP がコーナーを早く見るぶん実行可能性は上がりうる。両効果があるので実測必須。
            # 解く変数が N に比例するので制御周期（実測16Hz）も併せて見ること。
            self.declare_parameter("N", cfg_mpc.N)
            # N と相互作用するので必ずセットで振れるようにしておく。true だと
            # vmax_dyn = sqrt(ay_max / max|kappa_pred[n:]|) を「ホライズン全体の最悪曲率」で
            # 決めるため、N を伸ばすほど遠方のカーブに引っ張られて保守的＝遅くなる。
            # false だと「その1点の曲率」だけで決めるので先読み減速が消える。
            self.declare_parameter("use_max_kappa_pred", cfg_mpc.use_max_kappa_pred)
            self.declare_parameter("accel_low_pass_gain", mpc_cfg.accel_low_pass_gain)
            self.declare_parameter("steer_low_pass_gain", mpc_cfg.steer_low_pass_gain)
            self.declare_parameter("wp_id_offset", mpc_cfg.wp_id_offset)
            # 後退（スタック脱出）まわりも走行中に振れるようにする（2026-07-30 追加）。
            # 後退はスタック時にしか起きず、1回の eval で観測できる回数が2回程度しかない
            # ので、dev セッションを立ち上げたまま /control/mpc/escape_command を手で
            # publish して掃引できるようにしておく。値は self.<名前> のインスタンス属性に
            # 入れてクラス定数を隠す（クラス定数側が既定値のまま残るので参照箇所は不変）。
            self.declare_parameter("reverse_speed", self.REVERSE_SPEED)
            self.declare_parameter("reverse_accel", self.REVERSE_ACCEL)
            self.declare_parameter("reverse_max_distance", self.REVERSE_MAX_DISTANCE)
            self.declare_parameter("reverse_max_duration", self.REVERSE_MAX_DURATION)
            self.declare_parameter("reverse_cooldown", self.REVERSE_COOLDOWN)
            self.declare_parameter("escape_fwd_speed", self.ESCAPE_FWD_SPEED)
            self.declare_parameter("escape_min_phase_sec", self.ESCAPE_MIN_PHASE_SEC)
            self.declare_parameter("escape_fwd_launch_max_sec", self.ESCAPE_FWD_LAUNCH_MAX_SEC)
            self.declare_parameter("escape_fwd_launch_mps", self.ESCAPE_FWD_LAUNCH_MPS)
            self.declare_parameter("escape_min_phase_m", self.ESCAPE_MIN_PHASE_M)
            self.declare_parameter("reverse_dist_escalate", self.REVERSE_DIST_ESCALATE)
            self.declare_parameter("reverse_dist_cap", self.REVERSE_DIST_CAP)
            # 【2026-08-17】streak の窓。bt_navigator の諦め抑止が連鎖で 8→14.4→25.9→40秒
            # と伸びるため、20秒だと**連鎖した瞬間に streak がリセットされ、
            # 「失敗するたびに後退を伸ばす」機構が本当に詰まった場面でだけ死ぬ**。
            # 実測: distance limit は42本全部で 3.0m（エスカレーション発火 0 回）、
            # time limit の最大 4.1s = streak 1 相当。2 以上に到達した痕跡が無い。
            self.declare_parameter("reverse_streak_reset_sec", self.REVERSE_STREAK_RESET_SEC)

        def param_cb(parameters):
            cfg_mpc = self._cfg.mpc # type: ignore
            mpc_cfg = self._mpc_cfg

            def update_Q(index: int, value: float):
                cfg_mpc.Q[index] = value
                mpc_cfg.Q = sparse.diags(cfg_mpc.Q)
                self._mpc.update_Q(mpc_cfg.Q)
                self.get_logger().warn(f"Q[{index}] was updated to '{value}'")

            def update_R(index: int, value: float):
                cfg_mpc.R[index] = value
                mpc_cfg.R = sparse.diags(cfg_mpc.R)
                self._mpc.update_R(mpc_cfg.R)
                self.get_logger().warn(f"R[{index}] was updated to '{value}'")

            def update_QN(index: int, value: float):
                cfg_mpc.QN[index] = value
                mpc_cfg.QN = sparse.diags(cfg_mpc.QN)
                self._mpc.update_QN(mpc_cfg.QN)
                self.get_logger().warn(f"QN[{index}] was updated to '{value}'")

            for param in parameters:
                if param.name == "v_max" and param.type_ == Parameter.Type.DOUBLE:
                    # NOTE: mpc_cfg.v_max is m/s everywhere else (see create_mpc()'s
                    # kmh_to_m_per_sec() at construction time, and _control()'s use of
                    # self._mpc_cfg.v_max) — keep this consistent or the min()-based
                    # speed cap in _control() silently stops binding.
                    mpc_cfg.v_max = kmh_to_m_per_sec(param.value)
                    self._mpc.update_v_max(mpc_cfg.v_max)
                    v_ref: List[float] = [mpc_cfg.v_max] * len(self._reference_path.waypoints)
                    self._reference_path.set_v_ref(v_ref)

                    self.get_logger().warn(f"v_max was updated to '{param.value}' [km/h] ({mpc_cfg.v_max:.3f} [m/s])")

                elif param.name == "steering_tire_angle_gain_var" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.steering_tire_angle_gain_var = param.value
                    self.get_logger().warn(f"steering_tire_angle_gain_var was updated to '{param.value}'")

                elif param.name == "Q0" and param.type_ == Parameter.Type.DOUBLE:
                    update_Q(0, param.value)
                elif param.name == "Q1" and param.type_ == Parameter.Type.DOUBLE:
                    # Q1 is the *base* the offset schedule interpolates from, so a manual
                    # sweep has to move the base too or the schedule would put it back.
                    # The schedule's state is created later in _initialize(); a set that
                    # somehow lands before then must not raise, because an exception here
                    # takes the controller down for the rest of the race.
                    if hasattr(self, "_q_psi_base"):
                        self._q_psi_base = param.value
                        self._q_psi_applied = param.value
                    update_Q(1, param.value)
                elif param.name == "q_psi_offset" and param.type_ == Parameter.Type.DOUBLE:
                    self._q_psi_offset = param.value
                    self.get_logger().warn(f"q_psi_offset was updated to '{param.value}'")
                elif param.name == "offset_full_scale" and param.type_ == Parameter.Type.DOUBLE:
                    self._offset_full_scale = param.value
                    self.get_logger().warn(f"offset_full_scale was updated to '{param.value}'")
                elif param.name == "Q2" and param.type_ == Parameter.Type.DOUBLE:
                    update_Q(2, param.value)


                elif param.name == "R0" and param.type_ == Parameter.Type.DOUBLE:
                    update_R(0, param.value)
                elif param.name == "R1" and param.type_ == Parameter.Type.DOUBLE:
                    update_R(1, param.value)

                elif param.name == "QN0" and param.type_ == Parameter.Type.DOUBLE:
                    update_QN(0, param.value)
                elif param.name == "QN1" and param.type_ == Parameter.Type.DOUBLE:
                    update_QN(1, param.value)
                elif param.name == "QN2" and param.type_ == Parameter.Type.DOUBLE:
                    update_QN(2, param.value)

                elif param.name == "ay_max" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.ay_max = param.value
                    self._mpc.update_ay_max(param.value)
                    self.get_logger().warn(f"ay_max was updated to '{param.value}'")

                # a_min / a_max を動的に振れるようにしておく（2026-07-28 追加）。
                # 両者は2箇所で効く:
                #   1) _compute_acceleration_command() の毎tickのクリップ → 即座に反映
                #   2) compute_speed_profile() の前向き・後ろ向きパス（カーブ手前の減速量を決める）
                #      → 参照経路が再構築されるタイミングで反映される。_should_rebuild_reference_path()
                #        は変化が無くても REBUILD_FALLBACK_LOOPS(=100) で必ず引き直すので、
                #        遅くとも数秒で速度プロファイルにも乗る。
                # 特に a_min は「シミュレータが受け付ける制動 -8.0m/s^2 に対し -2.5 しか
                # 使っていない」ことが分かっており（vehicle.yaml の maxDeceleration、かつ
                # --steer-source ackermann では accel/brake_map は制御経路に入らない）、
                # 走行中に振って詰められるようにしておく価値が大きい。
                elif param.name == "a_min" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.a_min = param.value
                    self.get_logger().warn(f"a_min was updated to '{param.value}'")

                elif param.name == "a_max" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.a_max = param.value
                    self.get_logger().warn(f"a_max was updated to '{param.value}'")

                elif param.name == "accel_low_pass_gain" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.accel_low_pass_gain = param.value
                    self.get_logger().warn(f"accel_low_pass_gain was updated to '{param.value}'")

                elif param.name == "steer_low_pass_gain" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.steer_low_pass_gain = param.value
                    self.get_logger().warn(f"steer_low_pass_gain was updated to '{param.value}'")

                # 制御遅延の速度適応補償（MPC._init_problem の "Consider control delay" 参照）。
                # 遅延は時間で効くのに wp_id_offset は固定の点数＝距離なので、resolution=0.6m /
                # offset=2 は約12m/sの地点でしか正しくない。>0 にすると毎tick
                # offset = round(v * steer_delay_time / resolution) を使う。
                # 実操舵レート[rad/s]。MPC へは steering_tire_angle_gain_var で割った
                # scaled 値を渡す規約（create_mpc と同じ換算）を守ること。
                elif param.name == "steer_rate_max" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.steer_rate_max = param.value
                    self._mpc.max_steering_rate = param.value / mpc_cfg.steering_tire_angle_gain_var
                    self.get_logger().warn(f"steer_rate_max was updated to '{param.value}' [rad/s]")

                # 舵角上限[deg]。QPの入力制約 umin/umax[1] は tan(delta)/length の形で
                # 持っているので、同じ変換で書き戻す。
                elif param.name == "delta_max_deg" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.delta_max = np.deg2rad(param.value)
                    limit = np.tan(mpc_cfg.delta_max) / self._car.length
                    self._mpc.input_constraints["umin"][1] = -limit
                    self._mpc.input_constraints["umax"][1] = limit
                    self.get_logger().warn(f"delta_max_deg was updated to '{param.value}' [deg]")

                elif param.name == "use_max_kappa_pred" and param.type_ == Parameter.Type.BOOL:
                    self._mpc.use_max_kappa_pred = param.value
                    self.get_logger().warn(f"use_max_kappa_pred was updated to '{param.value}'")

                elif param.name == "N" and param.type_ == Parameter.Type.INTEGER:
                    self._mpc.update_N(param.value)
                    self.get_logger().warn(f"N was updated to '{param.value}'")

                elif param.name == "steer_delay_time" and param.type_ == Parameter.Type.DOUBLE:
                    self._mpc.update_steer_delay_time(param.value)
                    self.get_logger().warn(f"steer_delay_time was updated to '{param.value}'")

                elif param.name == "e_y_center_blend" and param.type_ == Parameter.Type.DOUBLE:
                    self._mpc.update_e_y_center_blend(param.value)
                    self.get_logger().warn(f"e_y_center_blend was updated to '{param.value}'")

                elif (param.name in WIDEN_PARAMS
                      and param.type_ == Parameter.Type.DOUBLE):
                    self._mpc.update_low_speed_widen(
                        **{WIDEN_PARAMS[param.name]: float(param.value)})
                    self.get_logger().warn(f"{param.name} was updated to '{param.value}'")

                elif (param.name in SEARCH_BAND_PARAMS
                      and param.type_ == Parameter.Type.DOUBLE):
                    self._mpc.update_search_band(
                        **{SEARCH_BAND_PARAMS[param.name]: float(param.value)})
                    self.get_logger().warn(f"{param.name} was updated to '{param.value}'")

                elif (param.name == "rival_margin_scale"
                      and param.type_ == Parameter.Type.DOUBLE):
                    self._mpc.update_rival_margin_scale(float(param.value))
                    self.get_logger().warn(f"rival_margin_scale was updated to '{param.value}'")

                elif param.name == "wp_id_offset" and param.type_ == Parameter.Type.INTEGER:
                    mpc_cfg.wp_id_offset = param.value
                    self._mpc.update_wp_id_offset(param.value)
                    self.get_logger().warn(f"wp_id_offset was updated to '{param.value}'")

                elif (param.name in ("reverse_speed", "reverse_accel",
                                     "reverse_max_distance", "reverse_max_duration",
                                     "reverse_cooldown", "escape_fwd_speed",
                                     "escape_min_phase_sec", "escape_min_phase_m",
                                     "reverse_dist_escalate", "reverse_dist_cap",
                                     "reverse_streak_reset_sec")
                      and param.type_ == Parameter.Type.DOUBLE):
                    # 次の tick から効く。実行中の後退にも即座に反映されるが、
                    # 距離・時間上限は開始時ではなく毎tick比較なので途中で縮めれば
                    # その場で打ち切られる（掃引時はそれで構わない）。
                    attr = {
                        "reverse_speed": "REVERSE_SPEED",
                        "reverse_accel": "REVERSE_ACCEL",
                        "reverse_max_distance": "REVERSE_MAX_DISTANCE",
                        "reverse_max_duration": "REVERSE_MAX_DURATION",
                        "reverse_cooldown": "REVERSE_COOLDOWN",
                        "escape_fwd_speed": "ESCAPE_FWD_SPEED",
                        "escape_min_phase_sec": "ESCAPE_MIN_PHASE_SEC",
                        "escape_min_phase_m": "ESCAPE_MIN_PHASE_M",
                        "escape_fwd_launch_max_sec": "ESCAPE_FWD_LAUNCH_MAX_SEC",
                        "escape_fwd_launch_mps": "ESCAPE_FWD_LAUNCH_MPS",
                        "reverse_dist_escalate": "REVERSE_DIST_ESCALATE",
                        "reverse_dist_cap": "REVERSE_DIST_CAP",
                        "reverse_streak_reset_sec": "REVERSE_STREAK_RESET_SEC",
                    }[param.name]
                    setattr(self, attr, float(param.value))
                    self.get_logger().warn(f"{attr} was updated to '{param.value}'")

            return SetParametersResult(successful=True)

        declatre_parameters()
        # 宣言した値を MPC へ流し込む。ここは _initialize() の **後** に走るので
        # self._mpc は既にある。launch の -p や params-file による上書きは
        # declare_parameter の時点で入っているが、set パラメータのコールバックは
        # 初期宣言では呼ばれないため、ここで一度だけ明示的に押し込む必要がある。
        self._mpc.update_low_speed_widen(
            **{arg: float(self.get_parameter(name).value)
               for name, arg in WIDEN_PARAMS.items()})
        self._mpc.update_search_band(
            **{arg: float(self.get_parameter(name).value)
               for name, arg in SEARCH_BAND_PARAMS.items()})
        self._mpc.update_rival_margin_scale(
            float(self.get_parameter("rival_margin_scale").value))
        self.add_on_set_parameters_callback(param_cb)

    def _initialize(self) -> None:
        def create_obstacles() -> List[Obstacle]:
            use_csv_obstacles = self._cfg.obstacles.csv_path != "" # type: ignore
            if use_csv_obstacles:
                obstacles_file_path = self.in_pkg_share(self._cfg.obstacles.csv_path) # type: ignore
                obs_x, obs_y = load_waypoints(obstacles_file_path)
                obstacles = []
                for cx, cy in zip(obs_x, obs_y):
                    obstacles.append(Obstacle(cx=cx, cy=cy, radius=self._cfg.obstacles.radius)) # type: ignore
                self._obstacle_manager = ObstacleManager(self._map, obstacles)
                return obstacles
            else:
                return []

        def create_car(ref_path: ReferencePath) -> BicycleModel:
            cfg_model = self._cfg.bicycle_model # type: ignore
            # safety_margin を明示指定できる（未指定なら従来どおり width/sqrt(2)）。
            # 経緯は spatial_bicycle_models._compute_safety_margin() のコメント参照。
            # 変更したら bt_navigator 側 racing.yaml の corridor_margin も揃えること。
            return BicycleModel(
                ref_path,
                cfg_model.length,
                cfg_model.width,
                1.0 / self._cfg.mpc.control_rate, # type: ignore
                safety_margin=getattr(cfg_model, "safety_margin", None))

        def create_mpc(car: BicycleModel) -> Tuple[MPCConfig, MPC]:
            cfg_mpc = self._cfg.mpc # type: ignore

            mpc_cfg = MPCConfig(
                cfg_mpc.N,
                sparse.diags(cfg_mpc.Q),
                sparse.diags(cfg_mpc.R),
                sparse.diags(cfg_mpc.QN),
                kmh_to_m_per_sec(self.BUG_VEL if self.USE_BUG_ACC else cfg_mpc.v_max),
                cfg_mpc.a_min,
                cfg_mpc.a_max,
                cfg_mpc.ay_max,
                np.deg2rad(cfg_mpc.delta_max_deg),
                cfg_mpc.steer_rate_max,
                cfg_mpc.control_rate,
                cfg_mpc.steering_tire_angle_gain_var,
                cfg_mpc.accel_low_pass_gain,
                cfg_mpc.steer_low_pass_gain,
                cfg_mpc.wp_id_offset,
                cfg_mpc.use_max_kappa_pred)

            state_constraints = {
                "xmin": np.array([-np.inf, -np.inf, -np.inf]),
                "xmax": np.array([np.inf, np.inf, np.inf])}
            input_constraints = {
                "umin": np.array([0.0, -np.tan(mpc_cfg.delta_max) / car.length]),
                "umax": np.array([mpc_cfg.v_max, np.tan(mpc_cfg.delta_max) / car.length])}

            # mpcからのsteer指令出力は、gainを掛けて出力され、その状態で車体のsteer rate limit が適用されるため、
            # mpcの制御計算におけるsteer_rate_maxは、実際のsteer_rate_maxをgainで除した値で設定する
            scaled_steer_rate_max = mpc_cfg.steer_rate_max / mpc_cfg.steering_tire_angle_gain_var

            mpc = MPC(
                car,
                mpc_cfg.N,
                mpc_cfg.Q,
                mpc_cfg.R,
                mpc_cfg.QN,
                state_constraints,
                input_constraints,
                mpc_cfg.ay_max,
                scaled_steer_rate_max,
                mpc_cfg.wp_id_offset,
                self.USE_OBSTACLE_AVOIDANCE,
                mpc_cfg.use_max_kappa_pred)

            # ⚠️ スラックの値をここで読んではいけない。この関数は _initialize() から
            # 呼ばれ、パラメータの宣言 (declatre_parameters) より **先に** 走るため
            # ParameterNotDeclaredException でノードが起動時に落ちる（上の
            # q_psi_offset と同じ罠。2026-08-03 実測: 車が1周も走らなかった）。
            # 宣言と同じ場所で seed する。
            # 横偏差の追従目標（0.0=参照線 / 1.0=走路中心）。config に無ければ従来どおり。
            mpc.update_e_y_center_blend(
                float(getattr(cfg_mpc, "e_y_center_blend", 1.0)))
            # 低速時の外側寄せ。⚠️ ここで get_parameter を使ってはいけない。create_mpc は
            # __init__ の _initialize() から呼ばれ、パラメータ宣言 (_setup_parameters_callback)
            # は **その後** に走る。2026-08-04 の eval で ParameterNotDeclaredException により
            # mpc_controller が起動時に落ちた。launch/ros2 param 側の値は宣言直後に
            # _setup_parameters_callback() が改めて push する。
            mpc.update_low_speed_widen(
                widen=float(getattr(cfg_mpc, "low_speed_widen", 0.0)),
                v_lo=float(getattr(cfg_mpc, "widen_v_lo", 2.0)),
                v_hi=float(getattr(cfg_mpc, "widen_v_hi", 5.0)),
                kappa_th=float(getattr(cfg_mpc, "widen_kappa_th", 0.06)))
            # 横方向の探索幅の制限。⚠️ 上と同じ理由で get_parameter は使えない。
            mpc.update_search_band(
                band=float(getattr(cfg_mpc, "search_band", 0.0)),
                min_width=float(getattr(cfg_mpc, "search_band_min_width", 0.2)))
            mpc.update_rival_margin_scale(
                float(getattr(cfg_mpc, "rival_margin_scale", 1.0)))

            return mpc_cfg, mpc

        def compute_speed_profile(car: BicycleModel, mpc_config: MPCConfig) -> None:
            speed_profile_constraints = {
                "a_min": mpc_config.a_min, "a_max": mpc_config.a_max,
                "v_min": 0.0, "v_max": mpc_config.v_max, "ay_max": mpc_config.ay_max}
            car.reference_path.compute_speed_profile(speed_profile_constraints)

        def create_ref_vel_configulator() -> Optional[ReferenceVelocityConfigulator]:
            if self._ref_vel_config_path is None:
                return None
            return ReferenceVelocityConfigulator(self, self._config_path, self._ref_vel_config_path)

        self._map, self._reference_path = build_map_and_reference_path(
            self._cfg, self.in_pkg_share, self.get_logger().info)
        # The only path whose corridor bounds were actually measured against the
        # occupancy grid. Every path rebuilt from a trajectory topic borrows its walls
        # from here, so keep it even after self._reference_path is replaced.
        self._width_reference_path = self._reference_path
        # 曲率ベースの速度プロファイル(compute_speed_profileの結果)の控え。
        # 制御ループはこれに上限を被せるだけにし、プロファイル自体は壊さない。
        self._base_v_ref: List[float] = []
        # 参照経路の再構築タイミング判定用（_should_rebuild_reference_path 参照）。
        self._last_rebuild_loop: int = -10**9
        self._last_rebuild_sample: Optional[Tuple[Tuple[float, float], ...]] = None
        self._car = create_car(self._reference_path)
        self._mpc_cfg, self._mpc = create_mpc(self._car)
        compute_speed_profile(self._car, self._mpc_cfg)

        self._ref_vel_configulator: Optional[ReferenceVelocityConfigulator] = create_ref_vel_configulator()

        self._trajectory: Optional[Trajectory] = None
        # Speed ceiling carried by the incoming trajectory; see _trajectory_callback.
        self._trajectory_speed_cap: Optional[float] = None

        # --- Lateral-offset-adaptive heading weight (see _applied_offset_callback) -----
        # Q[e_psi] is the single knob that decides whether a commanded lateral offset is
        # actually taken, and it trades directly against pace, so it is scheduled on how
        # much offset bt_navigator is currently asking for rather than fixed.
        # _q_psi_offset / _offset_full_scale are seeded in _setup_parameters_callback(),
        # which runs after this; only config-derived state belongs here.
        self._q_psi_base: float = float(self._cfg.mpc.Q[1])  # type: ignore
        self._q_psi_applied: float = self._q_psi_base
        self._applied_offset: float = 0.0

        # --- Reverse escape (see _update_reverse_escape) -------------------------------
        # The MPC itself cannot reverse: its spatial bicycle model is parameterised by
        # arc length along the path, so negative velocity is outside the formulation
        # (hence v_min is pinned to 0.0 everywhere). bt_navigator therefore asks *this*
        # node to take over and back the car up, instead of publishing onto
        # /control/command/control_cmd itself — two publishers on the control topic
        # would fight, since this node keeps publishing at control_rate regardless.
        self._reverse_request_time: Optional[rclpy.time.Time] = None
        self._reverse_active = False
        self._reverse_started_at: Optional[rclpy.time.Time] = None
        self._reverse_start_xy: Optional[Tuple[float, float]] = None
        self._reverse_cooldown_until: Optional[rclpy.time.Time] = None
        self._reverse_peak_speed = 0.0
        # 前進相で「実際に前へ出る」のを待つ猶予の期限（ESCAPE_FWD_LAUNCH_* 参照）。
        self._fwd_launch_until: Optional[rclpy.time.Time] = None
        # 実行中の動作がどちらの向きだったか。_escape_direction が途中で反転したことを
        # 検出して距離・時間の計測を測り直すために持つ。
        self._escape_active_direction = 0.0
        self._gear_restore_until: Optional[rclpy.time.Time] = None
        # Steering angle to hold while escaping, sent by bt_navigator (rad).
        self._reverse_steer = 0.0
        # +1 drive forward, -1 reverse. bt_navigator drives both halves of the
        # rocking maneuver directly: leaving the forward half to the MPC meant its
        # steer_rate_max (0.35 rad/s, ~1.3s to reach the escape angle) ate the whole
        # forward window, and a wedged pose is exactly where its QP struggles most.
        self._escape_direction = -1.0
        # 連続で脱出に入った回数（後退距離のエスカレーションに使う）
        self._escape_streak = 0
        self._escape_last_end = None
        self._path_constraints = None

        # 【前進の下限[m/s]・2026-08-08】0 で無効。適用は v_ref 側
        # （_update_ref_vel_from_configulator）で、脱出中は除外する。理由はそこのコメント。
        self.declare_parameter("min_forward_speed_kmh", 15.0)
        self._min_forward_mps = max(
            0.0,
            self.get_parameter("min_forward_speed_kmh").get_parameter_value().double_value / 3.6)
        self.get_logger().warn(
            f"🚦 前進の下限 {self._min_forward_mps * 3.6:.1f}km/h "
            f"({self._min_forward_mps:.2f}m/s) を v_ref に課す")

        # Obstacles
        # 【常に用意する・2026-08-07】ここは以前 USE_OBSTACLE_AVOIDANCE で囲まれていた。
        # V2X の購読を常時化した（_setup_pub_sub 参照）ので、コールバックが参照する
        # トラッカー・半径・時刻サンプルは**フラグに関係なく**存在しなければならない。
        # 囲んだままだと、フラグ false のときに _v2x_callback が AttributeError で落ちる。
        # 占有格子への焼き込み(_update_obstacles)だけは従来どおりフラグ配下に残す。
        if True:
            # CSV 由来の静的障害物。コリドー(subtract_obstacles)は V2X の円しか見ないので、
            # これを使うのは格子へ焼く経路＝free_space だけ。現行 config は csv_path="" で空。
            self._static_obstacles: List[Obstacle] = (
                create_obstacles() if self.FREE_SPACE_INCLUDES_RIVALS else [])
            self._dynamic_obstacles: List[Obstacle] = []
            self._obstacles_updated = bool(self._static_obstacles)
            v2x_cfg = self._cfg.v2x_obstacle_avoidance  # type: ignore
            self._v2x_tracker = V2XVehicleTracker(
                v_max_safety=float(v2x_cfg.v_max_safety),
                position_jump_threshold=float(v2x_cfg.position_jump_threshold),
                warn_callback=self.get_logger().warn,
            )
            self._v2x_vehicle_radius = float(v2x_cfg.vehicle_radius)
            mpc_N = int(self._cfg.mpc.N)  # type: ignore
            t_horizon = mpc_N / float(self._cfg.mpc.control_rate)  # type: ignore
            self._v2x_t_samples = [
                k * t_horizon / max(mpc_N - 1, 1) for k in range(mpc_N)
            ]
            # コリドー外の V2X 障害物で MPC のコリドー狭窄/反転が起きないよう、
            # ref-path 近傍のみに絞り込む。閾値 = max_width/2 + vehicle_radius + 余白。
            ref_max_width = float(self._cfg.reference_path.max_width)  # type: ignore
            self._v2x_corridor_threshold_sq = (
                ref_max_width / 2.0 + self._v2x_vehicle_radius + 0.5
            ) ** 2
            wps = self._reference_path.waypoints
            self._waypoint_xy = np.asarray(
                [(wp.x, wp.y) for wp in wps], dtype=np.float64)

        # Laps
        self._current_laps = 1
        self._last_lap_time = 0.0
        self._lap_times = [None] * (self.MAX_LAPS + 1) # +1 means include lap 0

        # condition
        self._last_condition = None
        self._last_colliding_time = None

        # stats
        self._stats = ExecutionStats(self.get_logger(), window_size=50, record_count_threshold=1000)

        # save config
        if self._cfg.common.save_config:
            self._save_config()

    def _save_config(self) -> None:
        now = datetime.now().strftime("%Y%m%d_%H%M%S")
        dst_dir = self.PKG_PATH + f"log/{now}"
        os.makedirs(dst_dir, exist_ok=True)
        shutil.copy(self._config_path, os.path.join(dst_dir, "config.yaml"))

    def _setup_pub_sub(self) -> None:
        # Publishers
        if self.USE_BUG_ACC:
          self._command_pub = self.create_publisher(
            AckermannControlBoostCommand, "/boost_commander/command", 1)
        else:
          # 【出力先を差し替え可能にする・2026-08-01】control_selector を挟んで
          # NMPC と MPPI を切り替える構成では、MPC は候補の指令を専用トピックへ出し、
          # 最終的な /control/command/control_cmd はセレクタだけが publish する。
          # 既定は従来どおりなので、セレクタを起動しない構成では挙動が一切変わらない。
          command_topic = self.declare_parameter(
              "command_topic", "/control/command/control_cmd").value
          # 出力先がセレクタ側なら、ギアもセレクタに任せる
          self._suppress_gear = (command_topic != "/control/command/control_cmd")
          self._command_pub = self.create_publisher(
            AckermannControlCommand, command_topic, 1)
          self._command_raw_pub = self.create_publisher(
            AckermannControlCommand, "/control/command/control_cmd_raw", 1)
          # 【実際に出ている指令を追う・2026-08-01】control_selector を挟む構成では、
          # PP が運転している間も MPC は解き続けている。その間 MPC は「自分の指令どおりに
          # 車が動いている」前提で内部状態（操舵レート制限の基準 previous_steering と
          # ローパスの _last_u）を進めるため、運転が戻ってきた瞬間に履歴と実車が食い違い、
          # 最初の指令が存在しない基準からクリップされる。
          # 後退脱出の終了処理には既に同じ引き継ぎが書いてある（"the MPC was bypassed
          # for the whole maneuver, so its steer-rate limiter still thinks the wheels are
          # where they were"）。PP への切替でだけ抜けていた非対称を埋める。
          # クロスフェード中は混ざった値が実際に出ているので、それに合わせるのが正しい。
          if command_topic != "/control/command/control_cmd":
              self.create_subscription(
                  AckermannControlCommand, "/control/command/control_cmd",
                  self._on_executed_command, 1)
          self.get_logger().info(
            f"use normal ackermann control command (topic={command_topic})")

        # Direction is selected by the gear, not by the sign of the speed command:
        # measured against AWSIM, REVERSE(20) + positive speed/acceleration drives the
        # car backwards (velocity_status reports it as negative), while a negative speed
        # command in either gear does nothing at all.
        self._gear_pub = self.create_publisher(
            GearCommand, "/control/command/gear_cmd", 1)
        # セレクタ構成でのギア中継（_publish_gear のコメント参照）。
        self._gear_relay_pub = self.create_publisher(
            GearCommand, "/control/mpc/gear_cmd", 1)

        # NOTE:評価環境での可視化のためにダミーのトピック名を使用
        self._mpc_pred_pub = self.create_publisher(
            MarkerArray, "/mpc/prediction", 1)
        self._mpc_pred_pub_dummy = self.create_publisher(
            MarkerArray, "/planning/scenario_planning/lane_driving/motion_planning/obstacle_stop_planner/virtual_wall", 1)

        latching_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        # NOTE:評価環境での可視化のためにダミーのトピック名を使用
        self._ref_path_pub = self.create_publisher(
            MarkerArray, "/mpc/ref_path", latching_qos)
        self._ref_path_pub_dummy = self.create_publisher(
            MarkerArray, "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/bound", latching_qos)

        # Subscribers
        self._odom_sub = self.create_subscription(
            Odometry, "/localization/kinematic_state", self._odom_callback, 1)
        self._control_mode_request_sub = self.create_subscription(
            Bool, "control/control_mode_request_topic", self._control_mode_request_callback, 1)
        # simple_trajectory_generator publishes with BEST_EFFORT/KEEP_LAST(1) — match it
        # so the subscription is QoS-compatible (rclpy default is RELIABLE).
        trajectory_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._trajectory_sub = self.create_subscription(
            Trajectory, "planning/scenario_planning/trajectory", self._trajectory_callback, trajectory_qos)
        self._stop_request_sub = self.create_subscription(
            Empty, "/control/mpc/stop_request", self._stop_request_callback, 1)
        self._reverse_request_sub = self.create_subscription(
            Float32MultiArray, "/control/mpc/escape_command", self._escape_command_callback, 1)
        # 脱出が出力を握っている間だけ真を流す（control_selector が最優先で通す）。
        self._escape_owns_pub = self.create_publisher(
            Bool, "/control/escape/owns_output", 1)
        # 【MPPI が運転している間は QP を解かない・2026-08-21】
        # MPC を MPPI で置き換える構成では、MPC の解は**車に一度も届かない**のに
        # 毎tick QP を組んで解いている（実測 平均15-28ms・最悪93ms）。2台構成では
        # 制御周期が 29.78Hz まで落ちて妥当性の足切り(30Hz)を割るので、
        # **挑戦者のほうが重い**という交絡が入る。脱出の実行係としては生かしたまま、
        # 追従の計算だけ止める。⚠️ 既定 false ＝ 従来どおり常に解く。
        self._mppi_engaged = False
        self._mppi_engaged_t = None
        self.create_subscription(
            Bool, "/control/mppi_engaged", self._on_mppi_engaged, 1)
        import os as _os2
        _idle = _os2.environ.get("MPC_IDLE_WHEN_MPPI", "false").strip().lower()
        self._idle_when_mppi = self.declare_parameter(
            "idle_when_mppi", _idle in ("true", "1", "yes")).value
        self._applied_offset_sub = self.create_subscription(
            Float32, "/bt_navigator/applied_offset", self._applied_offset_callback, 1)
        # 車体基準の空き[m]。FREE_SPACE_ANGLES_DEG の順（0=前, 90=左, 180=後, 270=右）。
        self._free_space_pub = self.create_publisher(
            Float32MultiArray, "/localization/free_space", 1)

        # 【スラックの重み・2026-08-03】bt_navigator が
        # 「相手の読めなさ ÷ この先のコース幅」から決めた値を受け取る。
        # MPC 側では決められない（この構成では V2X 障害物回避が有効でなく、
        # 相手の情報もコリドー各点のデータも bt_navigator にしか無い）。
        self._slack_weight_sub = self.create_subscription(
            Float32, "/planning/slack_weight", self._on_slack_weight, 1)

        # 【追い越しモード・2026-08-02】bt_navigator が追い越し中だけ true を出す。
        self._overtake_active_sub = self.create_subscription(
            Bool, "/control/overtake_active", self._on_overtake_active, 1)

        if self.use_sim_time:
            self._awsim_status_sub = self.create_subscription(
                Float32MultiArray, "/awsim/status", self._awsim_status_callback, 1)
            self._condition_sub = self.create_subscription(
                Int32, "/aichallenge/pitstop/condition", self._condition_callback, 1)

        # 【ギャップ追従・2026-08-07】他車の位置は常に購読する。
        # コールバックはトラッカー更新と円のリスト化だけで、占有格子には焼かない
        # （焼き込みは削除した update_path_constraints 用だった）。
        # 実際にコリドーへ反映するかは MPC 側の use_obstacle_avoidance が決める。
        self._v2x_sub = self.create_subscription(
            V2XVehiclePositionArray,
            "/v2x/vehicle_positions",
            self._v2x_callback,
            1)

    # 【発散の検出専用・閾値は桁で取る】
    # ⚠️2026-08-02: ここを「物理的に妥当な範囲」(舵角1.0rad)にしたところ、
    # ハイブリッド構成が出す steer=1.03〜1.46rad まで前回値に置き換えてしまい、
    # **車が一度も動かなくなった**（0周・置換18924回＝ほぼ全tick）。
    # そもそも落ちていた値は 3.4e38 超であり、桁で弾けば足りる。
    # 「範囲外だが発散ではない指令」を握り潰すのは、この関数の仕事ではない
    # （舵角の物理上限は車両側とMPCの制約が担う）。
    MAX_SANE_STEER = 1.0e6    # rad
    MAX_SANE_SPEED = 1.0e6    # m/s
    MAX_SANE_ACCEL = 1.0e6    # m/s^2

    def _create_ackerman_control_command(self, stamp, u, acc, bug_acc_enabled):
        v_cmd = u[0]
        steer_cmd = u[1]

        # 【NaN を車へ出さない・2026-08-02 実測で追加】
        # OSQP は primal infeasible のとき例外を投げず dec.x を NaN で埋めて返す。
        # その NaN がここまで届くと ROS のメッセージ検証が
        #   AssertionError: The 'steering_tire_angle' field must be a float
        # を投げ、_control のリトライ上限(50)を 1.4秒で使い切って
        # **mpc_controller ごと FATAL 終了**していた。実測では2台構成の全ハイブリッド
        # ランで発生し、生存したランが6周完走・ペナルティ2〜11件だったのに対し、
        # 死んだランは 0〜3周・5〜48件だった（同一ハーネス）。
        # 発生源(MPC.get_control)側にもガードを入れたが経路が複数あるため、
        # **車へ出す直前**でも塞ぐ。ここは最後の砦なので黙って落とさず必ず記録する。
        # ⚠️【isfinite だけでは足りない・2026-08-02 訂正】
        # 発火していたアサーションは
        #   assert not (v < -3.4e38 or v > 3.4e38) or math.isinf(v)
        # で、**NaN も inf も通過する**（NaN との比較は両方 False）。落ちるのは
        # 「有限だが桁外れに大きい値」だけ。OSQP は解が発散すると NaN ではなく
        # 巨大な有限値を返すため、`np.all(非ゼロ)` の判定も通って緩和ループにも
        # 入らない（実測の「緩和0回」と整合）。**大きさで弾く**必要がある。
        # 物理的な上限: 舵角は delta_max=32deg=0.559rad、gain を掛けても 1.0 未満。
        # 速度は v_max(50km/h=13.9m/s) を大きく超える指令は意味を持たない。
        bad = (not (math.isfinite(v_cmd) and math.isfinite(steer_cmd))
               or abs(steer_cmd) > self.MAX_SANE_STEER
               or abs(v_cmd) > self.MAX_SANE_SPEED)
        if bad:
            self.get_logger().error(
                f"制御指令が異常 (v={v_cmd}, steer={steer_cmd}); "
                f"前回の正常値 {self._last_finite_cmd} を維持します")
            v_cmd, steer_cmd = self._last_finite_cmd
        else:
            self._last_finite_cmd = (float(v_cmd), float(steer_cmd))
        if not math.isfinite(acc) or abs(acc) > self.MAX_SANE_ACCEL:
            acc = 0.0
        u = [v_cmd, steer_cmd]

        ackerman_cmd = array_to_ackermann_control_command(stamp.to_msg(), [v_cmd, steer_cmd], acc)

        if not self.USE_BUG_ACC:
            return ackerman_cmd

        ackerman_boost_cmd = AckermannControlBoostCommand()
        ackerman_boost_cmd.command = ackerman_cmd
        ackerman_boost_cmd.boost_mode = bug_acc_enabled
        return ackerman_boost_cmd

    def _publish_control_command(self, stamp, u, acc, bug_acc_enabled):
        cmd = self._create_ackerman_control_command(stamp, u, acc, bug_acc_enabled)

        # publish raw control command
        self._command_raw_pub.publish(cmd)

        # compensate steering angle for the real vehicle
        # AWSIMにおいても後段のactuation_cmd_converter でgainを考慮した指令を生成するため、実機/sim問わず
        # gain を掛ける
        cmd.lateral.steering_tire_angle *= self._mpc_cfg.steering_tire_angle_gain_var
        self._command_pub.publish(cmd)
        # 自分が出した指令を覚えておく（MPC の内部単位＝gain を掛ける前）。
        # セレクタ構成の echo が「自分の指令そのもの」かどうかの判定に使う。
        # 判定の意味は _apply_executed_command のコメント参照。
        # 【単一値ではなく履歴で持つ・2026-08-11 実測で修正】
        # echo は publish から約1tick遅れて返る。単一値にしておくと、照合する頃には
        # ここが既に次の指令へ進んでおり、**自分の指令なのに一致しない**＝ゲートが
        # ほぼ必ず素通りして、結局その古い echo が適用されていた。
        # 直近数tickのどれかと一致すれば「自分のものが返ってきた」と判定する。
        hist = getattr(self, "_own_cmd_hist", None)
        if hist is None:
            hist = self._own_cmd_hist = []
        hist.append((float(u[0]), float(u[1])))
        if len(hist) > 12:
            del hist[:-12]


    def _odom_callback(self, msg: Odometry) -> None:
        self._odom = msg

    def _on_slack_weight(self, msg) -> None:
        """コリドー違反の代償を更新する。単位は Q[e_y] の倍率（無次元）。

        ⚠️ 絶対値ではない。絶対値を配って車がコース外へ出た実測がある
        （MPC.py の __init__ のコメント参照）。
        """
        try:
            w = float(msg.data)
            if not math.isfinite(w) or w < 0.0:
                return
            self._mpc.update_slack_weight(w)
            self.get_logger().info(f"🎲 違反の代償を Q[e_y]x{w:.2f} に更新",
                                   throttle_duration_sec=5.0)
        except Exception as ex:
            self.get_logger().warn(f"スラック重みの更新に失敗: {ex}", once=True)

    def _on_overtake_active(self, msg) -> None:
        """bt_navigator の追い越し中フラグで MPC の制約とコストを切り替える。

        追い越しと清走は要求が正反対である。清走はレースラインに乗り続けること、
        追い越しは**渡された回避軌道に素直に従うこと**。同じ制約とコストで両方を
        こなそうとした結果が「横へずらしても車線中央へ戻ろうとして詰まる」だった。
        """
        want = bool(msg.data)
        if want == self._overtake_active:
            return
        if not self.get_parameter("overtake_mode").value:
            self._overtake_active = want
            return
        self._overtake_active = want
        try:
            if want:
                self._enter_overtake_mode()
            else:
                self._leave_overtake_mode()
        except Exception as e:   # モード切替で制御を止めない
            self.get_logger().error(f"追い越しモードの切替に失敗: {e}")

    def _enter_overtake_mode(self) -> None:
        cfg_mpc = self._cfg.mpc          # type: ignore
        mpc_cfg = self._mpc_cfg
        # 戻すための退避（1回だけ）
        if self._normal_mode_values is None:
            self._normal_mode_values = dict(
                blend=float(getattr(cfg_mpc, "e_y_center_blend", 1.0)),
                q=list(cfg_mpc.Q),
                safety_margin=float(self._mpc.model.safety_margin),
                # V2X 未設定の構成では属性自体が無い。ここで例外を出すと
                # モード全体が入らない（実測: 切替0回で、原因は try/except に
                # 隠れていた）。無ければ触らない。
                v2x_radius=getattr(self, "_v2x_vehicle_radius", None),
                v_max=float(self._mpc.input_constraints['umax'][0]),
            )
        n = self._normal_mode_values
        # ④⑤ 車線中央維持をやめ、渡された追い越し軌道を横方向の目標にする
        self._mpc.update_e_y_center_blend(
            float(self.get_parameter("overtake_e_y_blend").value))
        # ④ 目標軌道への追従コストを強める（Q の e_y 成分）
        q = list(n["q"])
        q[0] *= float(self.get_parameter("overtake_q_e_y_scale").value)
        mpc_cfg.Q = sparse.diags(q)
        self._mpc.update_Q(mpc_cfg.Q)
        # ①② 壁までの安全余裕を絞る＝lateral boundary を広げる
        self._mpc.model.safety_margin = \
            n["safety_margin"] * float(self.get_parameter("overtake_safety_margin_scale").value)
        # ② 追い越し対象の仮想サイズを絞る
        if n["v2x_radius"] is not None:
            self._v2x_vehicle_radius = \
                n["v2x_radius"] * float(self.get_parameter("overtake_v2x_radius_scale").value)
        # ③ 速度上限
        self._mpc.update_v_max(
            n["v_max"] * float(self.get_parameter("overtake_v_max_scale").value))
        self.get_logger().warn(
            f"🏎️ 追い越しモードへ: blend={self._mpc.e_y_center_blend:.2f} "
            f"Q[e_y]={q[0]:.1f} margin={self._mpc.model.safety_margin:.3f} "
            f"v2x_r={getattr(self, '_v2x_vehicle_radius', float('nan')):.3f} v_max={self._mpc.input_constraints['umax'][0]:.2f}")

    def _leave_overtake_mode(self) -> None:
        n = self._normal_mode_values
        if n is None:
            return
        cfg_mpc = self._cfg.mpc          # type: ignore
        mpc_cfg = self._mpc_cfg
        self._mpc.update_e_y_center_blend(n["blend"])
        mpc_cfg.Q = sparse.diags(list(n["q"]))
        self._mpc.update_Q(mpc_cfg.Q)
        self._mpc.model.safety_margin = n["safety_margin"]
        if n["v2x_radius"] is not None:
            self._v2x_vehicle_radius = n["v2x_radius"]
        self._mpc.update_v_max(n["v_max"])
        self.get_logger().warn("🏁 追い越しモードを解除（平常時の制約とコストへ復帰）")

    def _control_mode_request_callback(self, msg):
        if msg.data and not self._enable_control:
            self.get_logger().info("Control mode request received")
            self._enable_control = True

    def _v2x_callback(self, msg: V2XVehiclePositionArray) -> None:
        # 【相手の読めなさを測る・2026-08-03】
        # レースは計算どおりにならない。相手が動く以上、コリドー違反の代償を
        # 固定値にするのは誤り。相手の性格（速い/遅い、攻撃的/慎重）を推定する道も
        # あるが、**相手はこちらの動きに反応する**ので分類は当てにならない。
        # 代わりに「**MPC が障害物として使っている予測が、実際どれだけ外れたか**」を
        # 測る。相手が誰であれ何をしていても、そのまま「いま近づいてよいか」になる。
        # こちらに反応して動く相手ほど誤差が大きく出て、自動的に慎重になる。
        #
        # ⚠️ V2X には位置しか入っていない（position/covariance/header/vehicle_id）。
        # 自前で等速予測を書くと「その場に留まる」予測になり、誤差＝相手の速度に
        # なってしまう（実測で確認）。必ずトラッカーの predict_all を使うこと。
        now_s = self.get_clock().now().nanoseconds * 1e-9
        try:
            actual = {}
            for v in (getattr(msg, "vehicles", None) or []):
                vid = getattr(v, "vehicle_id", getattr(v, "id", None))
                p_ = getattr(v, "position", v)
                actual[vid] = (float(p_.x), float(p_.y))
            if self._last_pred is not None:
                pt, pred = self._last_pred
                if abs(now_s - pt) < 0.5:
                    errs = [math.hypot(actual[k][0] - pred[k][0], actual[k][1] - pred[k][1])
                            for k in actual if k in pred]
                    if errs:
                        e = sum(errs) / len(errs)
                        self._rival_pred_err = (0.8 * self._rival_pred_err + 0.2 * e
                                                if self._rival_pred_err > 0 else e)
        except Exception as ex:
            self.get_logger().warn(f"相手の予測誤差の更新に失敗: {ex}", once=True)

        self._v2x_tracker.update(msg)

        # 次回の比較用に、**いま使っている予測器**で dt 先を予測して残す。
        try:
            dt = self._pred_check_dt
            nxt = {vid: pts[0]
                   for vid, pts in self._v2x_tracker.predict_all([dt]).items() if pts}
            self._last_pred = (now_s + dt, nxt)
            if self._slack_base_weight > 0.0:
                # 予測が外れるほどコリドー違反の代償を高くする＝離れて走る。
                w = self._slack_base_weight * (1.0 + self._slack_err_gain * self._rival_pred_err)
                self._mpc.update_slack_weight(w)
                self.get_logger().info(
                    f"🎲 相手の予測誤差 {self._rival_pred_err:.2f}m -> 違反の代償 {w:.1f}",
                    throttle_duration_sec=2.0)
        except Exception as ex:
            self.get_logger().warn(f"予測の保存に失敗: {ex}", once=True)

        predictions = self._v2x_tracker.predict_all(self._v2x_t_samples)
        self._dynamic_obstacles = predictions_to_obstacles(
            predictions, self._v2x_vehicle_radius)
        self._obstacles_updated = True

        # 【ギャップ追従・2026-08-07】MPC へ他車を **円のまま** 渡す。
        # 占有格子に焼いてレイキャストで縁を読み直す工程は削除した。
        # コリドー近傍に絞るのは従来どおり（遠くの車で隙間を潰さないため）。
        # ⚠️ 毎回新しいリストを渡すこと。MPC は参照を保持するので、使い回して
        #    in-place で書き換えると制御ループの途中で中身が変わる。
        mpc = getattr(self, "_mpc", None)
        if mpc is not None:
            kept = self._filter_obstacles_to_corridor(self._dynamic_obstacles)
            mpc.update_rivals([(ob.cx, ob.cy, ob.radius) for ob in kept])

    def _filter_obstacles_to_corridor(self, obstacles: List[Obstacle]) -> List[Obstacle]:
        if not obstacles or self._waypoint_xy.size == 0:
            return obstacles
        thr_sq = self._v2x_corridor_threshold_sq
        wps = self._waypoint_xy
        kept: List[Obstacle] = []
        for ob in obstacles:
            dxy = wps - np.array([ob.cx, ob.cy], dtype=np.float64)
            if np.min(np.einsum('ij,ij->i', dxy, dxy)) <= thr_sq:
                kept.append(ob)
        return kept

    def _on_executed_command(self, msg) -> None:
        """車両へ実際に出ている指令へ内部状態を合わせる。

        自分が選ばれている間は自分の指令とほぼ一致するので実質無害。
        選ばれていない間だけ意味を持つ。単位は publish しているものと同じ
        （array_to_ackermann_control_command は u[1] をそのまま入れている）。
        """
        # 購読の設置(_setup_pub_sub)は MPC 本体の生成より先に走るので、
        # 属性がまだ無い状態でコールバックが来うる。getattr で防御する。
        mpc = getattr(self, "_mpc", None)
        if mpc is None:
            return
        # 【echo は必ず物理範囲へ丸める・2026-08-11 実測で追加】
        # ここは **セレクタ構成でだけ** 張られる購読なので、この経路には
        #     mpc_controller -> control_cmd_nmpc -> selector -> control_cmd -> ここ
        # という閉ループがある。一方 MPC.py:821-824 の操舵レート制限は
        #     delta = clip(delta, previous_steering ± max_delta_change)
        #     previous_steering = delta
        # と **相対的にしかクリップしない**＝絶対値の歯止めが無い積分器で、基準が
        # 一度でも実現不能な値になると二度と戻ってこない。
        # 実測(run 20260811-200446, USE_MPPI=true): 舵角が START の1秒で
        #   0.8178 -> 792 -> 1.31e6 rad と発散し、全舵角のまま6.5m這って
        #   ヨーが70度回り壁へ。0周・総移動15.4m。同じビルドでセレクタ無しの
        #   run 20260811-180152 は v=0 のまま20秒 +0.047rad で微動だにしない。
        #   周期が 38Hz -> 8Hz へ落ちるのも、止まった後に QP が病的化した**結果**。
        # 実車の車輪は delta_max を超えられない（AWSIM 側でも飽和する）ので、
        # 丸めたほうがフィードバックとして正確でもある。1599行の後退脱出の
        # 引き継ぎが既に同じ clip をしており、そちらに合わせる。
        # 【MPC の内部状態をコールバックから触らない・2026-08-11 実測で修正】
        # 起動は MultiThreadedExecutor(num_threads=2) で、制御ループは main スレッド、
        # このコールバックは executor スレッド。ここで previous_steering / current_control
        # (warm start) を直接書くと、**QP の組み立て中に作用点と初期解が差し替わる**。
        # 実測(run 20260811-210147, USE_MPPI=true):
        #     QP構築 6.00回/tick 求解 6.00回/tick 再試行が起きたtick 100%  ← 91窓中87窓
        #   に対し、この購読が張られない構成(run 20260811-150715)は
        #     QP構築 1.00回/tick 再試行 0%                                ← 2695窓中2624窓
        #   毎tick 6回組み直すので asm が 4.4ms -> 19.3ms に見え、実周期が 13-16Hz へ。
        #   ⚠️「asm が遅い」も「CPU競合」も誤読だった。健全runは *2台* (qualify 2)、
        #     こちらは *1台* で、負荷が軽いほうが遅い。組み立て回数が6倍なだけ。
        # 値は受け取っておき、**制御スレッドの先頭**(_apply_executed_command)で適用する。
        # 【echo はワイヤ単位なので gain で割る・2026-08-11 実測で修正／これが真因】
        # _publish_control_command は publish の直前に
        #     cmd.lateral.steering_tire_angle *= steering_tire_angle_gain_var   (=1.639)
        # を掛けている（後段の actuation_cmd_converter がそれを前提にしている）。
        # つまり **トピック上の舵角は MPC の内部単位ではない**。それをそのまま
        # previous_steering へ書き戻していたので、閉ループ1往復ごとに 1.639倍される。
        #     0.047 * 1.639^n = 1.31e6  ->  n≈35往復 = 40Hz で 0.87秒
        #   実測(run 20260811-200446)の「START の1秒で 0.8178 -> 792 -> 1.31e6 rad」と一致。
        #   ±delta_max で丸めただけの版(run 20260811-210147)では echo が 0.559 で飽和し、
        #   出力が 0.559*1.639 = 0.916 に張り付いた（実測 |max| 0.907・定常 0.892）。
        #   車は全舵角のまま這って70度回り壁へ。0周・総移動10.3m。
        # 同じファイルの 632行/781行は実単位→MPC単位で**gainで割って**いる。ここだけ
        # 抜けていた。[[hybrid_five_defects_20260802]] の「単位/決定の重複」の系統。
        # ⚠️ ここで **delta_max に丸めてはいけない**（2026-08-11 の2台A/Bで判明）。
        #    config の delta_max はモデル側の値で車両の実際の舵角上限ではなく、
        #    それを超える指令は楔から抜けるときに実際に使われている
        #    （race94: ワイヤ上限0.916超えが66件・最大1.146、通常構成）。
        #    丸めると楔で死ぬ。[[steering_clamp_rejected_delta_max_is_not_the_limit]]
        #    さらに、丸めると下の「自分の指令か」の照合も壊れてゲートが素通りする。
        #    必要なのは単位換算の除算だけで、これは情報を落とさない。
        gain = float(self._mpc_cfg.steering_tire_angle_gain_var) or 1.0
        self._executed_cmd = (float(msg.longitudinal.speed),
                              float(msg.lateral.steering_tire_angle) / gain)

    def _apply_executed_command(self) -> None:
        """車へ実際に出ている指令へ内部状態を合わせる（制御スレッドから呼ぶ）。

        自分が選ばれている間は自分の指令とほぼ一致するので実質無害。
        選ばれていない間だけ意味を持つ。単位は publish しているものと同じ
        （array_to_ackermann_control_command は u[1] をそのまま入れている）。
        """
        echoed = getattr(self, "_executed_cmd", None)
        if echoed is None:
            return
        self._executed_cmd = None
        mpc = getattr(self, "_mpc", None)
        if mpc is None:
            return
        speed, steer = echoed
        # 【自分の指令が返ってきただけなら何もしない・2026-08-11 実測で追加】
        # この同期が意味を持つのは docstring のとおり **自分が選ばれていない間だけ**。
        # 選ばれている間の echo は自分の指令が1tick遅れて返ってくるだけなのに、
        # それで previous_steering を毎tick上書きすると、レート制限
        #     delta = clip(delta, previous_steering ± max_delta_change)
        # の基準が毎回**古い値へ巻き戻る**＝実効の操舵レートが落ちる。ここは
        # [[steer_rate_is_the_lateral_bottleneck]] で横方向の律速と実測済みの箇所。
        # 実測(run 20260811-212541, 単位修正後): 最高速は 1.76->9.50m/s まで戻ったが
        # スタック検知40回・v<0.5 45.3%・ラップ1が463秒。
        # なお MPPI は今日の全runで `稼働率0.0%`＝NMPC が常に選ばれており、
        # この経路は一度も必要になっていない。一致している間は触らないのが正しい。
        # ⚠️ 単一値との比較では効かない。echo は約1tick遅れて返るので、照合する頃には
        #    最新値が次の指令へ進んでおり一致しない（実測でゲートがほぼ素通りしていた）。
        #    直近12tickの履歴のどれかと一致すれば「自分のものが返ってきた」と見る。
        for own in reversed(getattr(self, "_own_cmd_hist", [])):
            if abs(steer - own[1]) < 1e-3 and abs(speed - own[0]) < 1e-2:
                return
        mpc.previous_steering = steer
        last_u = getattr(self, "_last_u", None)
        if last_u is not None:
            last_u[0] = speed
            last_u[1] = steer
        # warm start の先頭も実態に合わせる。ここがずれていると、戻った最初の解が
        # 「前回の自分の解」から出発してしまい、実車の状態と噛み合わない。
        cc = getattr(mpc, "current_control", None)
        if cc is not None and len(cc) >= 2:
            cc[0] = speed
            cc[1] = np.tan(steer) / mpc.model.length

    def _trajectory_callback(self, msg):
        self._trajectory = msg
        # bt_navigator expresses every speed decision it makes (the pre-overtake
        # deceleration to v_safe, the stuck-escape crawl, the emergency stop) by clamping
        # longitudinal_velocity_mps on *all* points of the trajectory it republishes.
        # The MPC otherwise takes its speed purely from ref_vel.yaml, so those limits were
        # silently discarded: ExecuteOvertakeAction waited for a deceleration that could
        # never happen and therefore never committed to the lateral maneuver, and the only
        # speed channel that still worked was the all-or-nothing /control/mpc/stop_request.
        #
        # Take the maximum over all points, i.e. "the fastest this trajectory allows
        # anywhere". A per-corner profile leaves this inert (the base raceline peaks at
        # 18.4m/s, above every ref_vel zone), while a global clamp comes through directly.
        if msg.points:
            self._trajectory_speed_cap = max(p.longitudinal_velocity_mps for p in msg.points)
        else:
            self._trajectory_speed_cap = None

    def _applied_offset_callback(self, msg: Float32) -> None:
        """Schedule Q[e_psi] on how much lateral offset bt_navigator is asking for.

        Q[e_psi]=1e8 against Q[e_y]=1e6 makes a standing lateral error almost free, so
        the controller settles into "parallel to the shifted reference but still off it"
        and a commanded overtake offset is never taken. Measured in a 3-car run with d1
        changed and d2 as an in-run control: ticks landing within 0.5 m of the commanded
        offset went 0.0% -> 25.8% and EmergencyStop 25 -> 4 on d1, while the untouched d2
        went 7.6% -> 1.6% and 17 -> 156 over the same window.

        It cannot simply be lowered: single-car eval over 6 laps is 285.14 s at 1e8,
        318.58 s at 1e7 and 350.99 s at 1e6 (~+33 s per decade), so there is no good
        fixed value. Instead it is interpolated geometrically -- the quantity spans
        decades -- between the configured weight at zero offset and q_psi_offset at
        full scale. bt_navigator eases the offset in over maneuver_length, so the weight
        moves smoothly with it and returns to full as soon as the maneuver ends.
        """
        self._applied_offset = float(msg.data)
        # The schedule's parameters are seeded during setup; a message that arrives
        # before that must be dropped rather than raise, since an exception on this
        # callback would take the controller down for the rest of the race.
        if not hasattr(self, "_offset_full_scale"):
            return
        mag = min(abs(self._applied_offset), self._offset_full_scale)
        frac = mag / self._offset_full_scale if self._offset_full_scale > 1e-6 else 0.0

        target = self._q_psi_base * (self._q_psi_offset / self._q_psi_base) ** frac
        # Only touch the solver when it actually moves; this runs at the bt_navigator rate.
        if abs(target - self._q_psi_applied) / max(self._q_psi_applied, 1.0) < 0.01:
            return

        q = list(self._cfg.mpc.Q)  # type: ignore
        q[1] = target
        self._mpc_cfg.Q = sparse.diags(q)
        self._mpc.update_Q(self._mpc_cfg.Q)
        self._q_psi_applied = target

    def _awsim_status_callback(self, msg):
        laps = int(msg.data[1])
        lap_time = msg.data[2]
        # section = int(msg.data[3])

        if self._current_laps is None:
            self._current_laps = 1 if laps == 0 else laps

        if laps > self._current_laps:
            self.get_logger().info(f'\033[32mLap {self._current_laps} completed! Lap time: {self._last_lap_time} s\033[0m')
            self._lap_times[self._current_laps] = self._last_lap_time
            self._current_laps = laps

        self._last_lap_time = lap_time

    def _condition_callback(self, msg: Int32):
        if self._last_condition is None:
            self._last_condition = msg.data

        diff_condition = msg.data - self._last_condition
        if diff_condition > 30.0:
            self._last_colliding_time = self.get_clock().now()
            self.get_logger().warning(f"Collision detected!")
        self._last_condition = msg.data

    def _on_mppi_engaged(self, msg: Bool) -> None:
        self._mppi_engaged = bool(msg.data)
        self._mppi_engaged_t = self.get_clock().now()

    def _mppi_owns_output(self) -> bool:
        """MPPI が運転していて、こちらの解が車に届かない状態か。"""
        if not self._idle_when_mppi or not self._mppi_engaged:
            return False
        if self._mppi_engaged_t is None:
            return False
        # 信号が途切れたら（MPPI が落ちた等）すぐ自分で解きに戻る。
        return (self.get_clock().now() - self._mppi_engaged_t).nanoseconds / 1e9 < 0.5

    def _escape_command_callback(self, msg: Float32MultiArray) -> None:
        # Receiving a message at all is the request (bt_navigator only publishes while it
        # wants to reverse); the payload is the steering angle to hold, chosen by
        # bt_navigator so the nose swings back towards the course centre line. Not
        # refreshing the timestamp is what ends the maneuver, so a crashed bt_navigator
        # cannot leave the car reversing indefinitely.
        if len(msg.data) < 2:
            return
        self._reverse_request_time = self.get_clock().now()
        self._escape_direction = 1.0 if float(msg.data[0]) >= 0.0 else -1.0
        self._reverse_steer = float(msg.data[1])

    def _publish_gear(self, command: int) -> None:
        # セレクタを挟む構成では発行者をセレクタ1つに絞る。3つが出していると
        # DRIVE が REVERSE を上書きして後退できない（2026-08-02 実測）。
        # 【捨てずにセレクタへ渡す・2026-08-11 実測で修正】
        # 抑止したまま「何も出さない」ので、セレクタ構成では**脱出の後退ギアが
        # 車に一度も届いていなかった**（セレクタは DRIVE を無条件に出し続ける）。
        # 実測(run 20260811-194255, USE_MPPI=true): 平均 0.02m/s・v<0.5 97.9%・0周。
        # MPPI の稼働率は 0.0% だったので、壊していたのはセレクタ経路のこの穴。
        # 出口は1つのままにしつつ、こちらの意図はセレクタへ転送する。
        # 【中継は状態なので毎tick出し直す・2026-08-11 実測で追加】
        # この関数は遷移でしか呼ばれない（呼び出しは4箇所、いずれも脱出の開始/終了）。
        # ところが受け手の control_selector は `_mpc_gear_fresh()` = **0.3秒以内**を
        # 要求する level 判定なので、後退ギアは publish から 0.3秒で失効し、残りの
        # 約3.5秒の後退相はセレクタ既定の DRIVE に戻る。DRIVE + 正の速度指令は
        # AWSIM では **前進** なので（[[awsim_control_interface_facts]]）、脱出の
        # 後退相はそのまま障害物へ突っ込む動作になる。
        # 実測(run 20260811-205422, USE_MPPI=true, 発散修正後): スタック検知21回・
        # v<0.5 47.2%・最高 2.63m/s・0周。edge で出して level で読む非対称が原因。
        # 意図は状態なので毎tick流す（_control から _republish_gear_relay で呼ぶ）。
        self._gear_command = command
        if getattr(self, "_suppress_gear", False):
            self._republish_gear_relay()
            return
        gear = GearCommand()
        gear.stamp = self.get_clock().now().to_msg()
        gear.command = command
        self._gear_pub.publish(gear)

    def _republish_gear_relay(self) -> None:
        """セレクタ構成で、いま要求しているギアを毎tick中継へ流し直す。

        セレクタ側は鮮度(0.3s)で「まだその要求が生きているか」を判定するので、
        黙ると DRIVE に戻る。この関数が黙るのは mpc_controller が止まったときだけで、
        そのときは DRIVE へ戻るのがフェイルセーフとして正しい。
        """
        if not getattr(self, "_suppress_gear", False):
            return
        pub = getattr(self, "_gear_relay_pub", None)
        if pub is None:
            return
        relay = GearCommand()
        relay.stamp = self.get_clock().now().to_msg()
        relay.command = getattr(self, "_gear_command", GearCommand.DRIVE)
        pub.publish(relay)

    def _publish_reverse_command(self) -> None:
        cmd = AckermannControlCommand()
        stamp = self.get_clock().now().to_msg()
        cmd.stamp = stamp
        cmd.lateral.stamp = stamp
        # Steer while backing up, towards the course centre line (bt_navigator picks the
        # sign; in reverse a left-hand steer swings the nose right). Backing up straight
        # leaves the heading unchanged, so resuming forward motion just drives into the
        # same wall or kart again -- observed as a repeating loop on the 3-car run.
        delta_max = self._mpc_cfg.delta_max  # already radians
        cmd.lateral.steering_tire_angle = float(
            np.clip(self._reverse_steer, -delta_max, delta_max))
        cmd.lateral.steering_tire_rotation_rate = 0.0
        cmd.longitudinal.stamp = stamp
        # Positive magnitudes: the REVERSE gear supplies the direction.
        # Magnitudes only: the gear supplies the direction (measured against AWSIM,
        # a negative speed command simply does nothing in either gear).
        speed = self.ESCAPE_FWD_SPEED if self._escape_direction > 0 else self.REVERSE_SPEED
        cmd.longitudinal.speed = float(speed)
        cmd.longitudinal.acceleration = float(self.REVERSE_ACCEL)
        self._command_pub.publish(cmd)
        # 【脱出が出力を握っていることを明示する・2026-08-21】
        # 復帰の判断は bt_navigator（独立ノード）が持ち、ここは QP を飛ばして
        # その指令を車の形に直すだけの実行係。ところが control_selector は
        # **中継ギアが REVERSE のときだけ**この出力を通す設計なので、
        # 脱出の**前進相（ギアは DRIVE）**は追従器側の出力に上書きされてしまう。
        # MPPI を常時 engage にすると、その上書きが毎回起きる。
        # 「誰が運転しているか」に関わらず脱出を通すために、握っている間だけ真を出す。
        # ⚠️ 受け手は freshness で判定するので False は出さない（出さなくなる＝終わり）。
        if self._escape_owns_pub is not None:
            self._escape_owns_pub.publish(Bool(data=True))

    def _update_reverse_escape(self, now, pose) -> bool:
        """Back the car up on bt_navigator's request.

        Returns True when the reverse maneuver owns the control output for this cycle,
        in which case the caller must not publish the MPC's own command.
        """
        request_fresh = (
            self._reverse_request_time is not None and
            (now - self._reverse_request_time).nanoseconds / 1e9 < self.REVERSE_REQUEST_TIMEOUT)

        if self._reverse_active:
            # bt_navigator は後退フェーズと前進フェーズを同じトピックで交互に出すので、
            # 実行中に _escape_direction が反転しうる。開始時刻・開始座標を引き継いだままだと
            # 「後退の途中経過」を前進側の上限(8.0m/4.0s)で判定することになり、後退の距離上限が
            # 一切効かなくなる。実測: REVERSE_MAX_DISTANCE=3.0m のはずが 3.83m まで下がり、
            # 前進側の time limit(4.0s) で切れていた。向きが変わったら別の動作として測り直す。
            if self._escape_direction != self._escape_active_direction:
                # 区間ごとの実績を残す。後退にかかった時間を後から測るにはここしかない
                # （反転後は同じ動作のまま前進へ続くので、終了ログは前進側しか表さない）。
                seg_t = (now - self._reverse_started_at).nanoseconds / 1e9
                seg_d = float(np.hypot(pose.x - self._reverse_start_xy[0],
                                       pose.y - self._reverse_start_xy[1]))
                held = (seg_t < self.ESCAPE_MIN_PHASE_SEC and
                        seg_d < self.ESCAPE_MIN_PHASE_M)
            else:
                held = False

            if held:
                # まだ動ききっていないので反転を保留し、今のフェーズを続ける。
                # _escape_direction を戻すのが要点で、ギア・速度・上限の選択・終了ログの
                # すべてがこの1変数を見ているため、ここを直せば下流は自動的に揃う。
                self._escape_direction = self._escape_active_direction
                self.get_logger().warn(
                    f"Escape phase hold: まだ {seg_t:.1f}s / {seg_d:.2f}m しか動いていない"
                    f"（最低 {self.ESCAPE_MIN_PHASE_SEC}s または {self.ESCAPE_MIN_PHASE_M}m）",
                    throttle_duration_sec=1.0)
            elif self._escape_direction != self._escape_active_direction:
                self.get_logger().warn(
                    f"Escape phase switched "
                    f"{'REV' if self._escape_active_direction < 0 else 'FWD'}"
                    f"->{'FWD' if self._escape_direction > 0 else 'REV'} "
                    f"(segment elapsed={seg_t:.1f}s, travelled={seg_d:.2f}m, "
                    f"peak={self._reverse_peak_speed:.2f}m/s)")
                self._escape_active_direction = self._escape_direction
                self._reverse_started_at = now
                self._reverse_start_xy = (pose.x, pose.y)
                self._reverse_peak_speed = 0.0
                # 前進へ移ったら、実際に前へ出るまで待つ猶予の期限を置く（絶対時刻なので
                # 起点を送り続けても待ち時間は伸びない）。
                self._fwd_launch_until = (
                    now + rclpy.time.Duration(seconds=self.ESCAPE_FWD_LAUNCH_MAX_SEC)
                    if (self._escape_direction > 0
                        and self.ESCAPE_FWD_LAUNCH_MAX_SEC > 0.0) else None)

            # 【前進相の計測は前へ出てから】後退の勢いを殺している間は相が始まっていない
            # ものとして起点を送る。これをしないと相の 2.5秒のうち約1.0秒が減速に食われ、
            # 正味 0.08m で「進んでいない」と判定されて後退へ戻される（定数のコメント参照）。
            if (self._fwd_launch_until is not None
                    and self._escape_active_direction > 0
                    and self._odom is not None
                    and now < self._fwd_launch_until
                    and float(self._odom.twist.twist.linear.x) <= self.ESCAPE_FWD_LAUNCH_MPS):
                self._reverse_started_at = now
                self._reverse_start_xy = (pose.x, pose.y)
                self.get_logger().warn(
                    "Escape forward launch: まだ前へ出ていないので前進相の計測を待つ "
                    f"(v={float(self._odom.twist.twist.linear.x):+.2f}m/s)",
                    throttle_duration_sec=1.0)

            elapsed = (now - self._reverse_started_at).nanoseconds / 1e9
            travelled = float(np.hypot(pose.x - self._reverse_start_xy[0],
                                       pose.y - self._reverse_start_xy[1]))
            # 掃引用。指令速度に対して実際に何m/s出たかを終了ログに残す。指令1.5に対して
            # 実測が頭打ちなら、それは指令追従ではなく AWSIM 側の後退速度上限を意味する。
            if self._odom is not None:
                self._reverse_peak_speed = max(
                    self._reverse_peak_speed,
                    abs(float(self._odom.twist.twist.linear.x)))
            reason = None
            if not request_fresh:
                reason = "request released"
            else:
                fwd = self._escape_direction > 0
                # 後退側だけ、連続失敗回数に応じて上限を伸ばす。前進側は従来どおり。
                grow = 1.0 + self.REVERSE_DIST_ESCALATE * float(self._escape_streak)
                rev_d = min(self.REVERSE_MAX_DISTANCE * grow, self.REVERSE_DIST_CAP)
                # 距離で終わらせたいので、時間側もその距離を走り切れる長さにする
                # （AWSIM の後退は 1.39m/s 頭打ち。余裕を 0.6s 持たせる）。
                rev_t = max(self.REVERSE_MAX_DURATION, rev_d / 1.39 + 0.6)
                max_t = self.ESCAPE_FWD_MAX_DURATION if fwd else rev_t
                max_d = self.ESCAPE_FWD_MAX_DISTANCE if fwd else rev_d
                if elapsed > max_t:
                    reason = f"time limit ({max_t}s)"
                elif travelled > max_d:
                    reason = f"distance limit ({max_d}m)"

            if reason is not None:
                self._reverse_active = False
                self._escape_last_end = now
                self._reverse_cooldown_until = now + rclpy.time.Duration(
                    seconds=self.REVERSE_COOLDOWN)
                # Hold DRIVE for a moment so the gear is definitely back before the MPC
                # starts commanding forward motion again.
                self._gear_restore_until = now + rclpy.time.Duration(seconds=0.5)
                self._publish_gear(GearCommand.DRIVE)
                self.get_logger().warn(
                    f"Reverse escape finished: {reason} "
                    f"(elapsed={elapsed:.1f}s, travelled={travelled:.2f}m, "
                    f"peak={self._reverse_peak_speed:.2f}m/s, "
                    f"cmd={self.ESCAPE_FWD_SPEED if self._escape_direction > 0 else self.REVERSE_SPEED:.2f}m/s)")
                # Start the resumed forward control from a standstill rather than from
                # whatever the MPC last commanded before the maneuver.
                self._last_u = np.array([0.0, 0.0])
                # The MPC was bypassed for the whole maneuver, so its steer-rate limiter
                # still thinks the wheels are where they were before we started reversing.
                # They are actually at the angle bt_navigator just held, so hand that over
                # or the first forward command is clipped around a baseline that does not
                # exist and the steering has to slew back from the wrong side.
                self._mpc.previous_steering = float(
                    np.clip(self._reverse_steer, -self._mpc_cfg.delta_max,
                            self._mpc_cfg.delta_max))
                return False

            self._publish_gear(
                GearCommand.DRIVE if self._escape_direction > 0 else GearCommand.REVERSE)
            self._publish_reverse_command()
            return True

        # Not reversing: make sure we hand the gear back after a maneuver.
        if self._gear_restore_until is not None:
            if now < self._gear_restore_until:
                self._publish_gear(GearCommand.DRIVE)
            else:
                self._gear_restore_until = None

        if not request_fresh:
            return False

        in_cooldown = (self._reverse_cooldown_until is not None and
                       now < self._reverse_cooldown_until)
        if in_cooldown:
            self.get_logger().warn(
                "Reverse requested but still in cooldown; ignoring.",
                throttle_duration_sec=2.0)
            return False

        # 連続失敗の計数。前回の脱出から間が空いていれば数え直す。
        if (self._escape_last_end is not None and
                (now - self._escape_last_end).nanoseconds / 1e9 < self.REVERSE_STREAK_RESET_SEC):
            self._escape_streak += 1
        else:
            self._escape_streak = 0
        self._reverse_active = True
        self._escape_active_direction = self._escape_direction
        self._reverse_started_at = now
        self._reverse_start_xy = (pose.x, pose.y)
        self._reverse_peak_speed = 0.0
        # 前進から始まる脱出も同じ扱いにする（相の切替と入口を揃える）。
        self._fwd_launch_until = (
            now + rclpy.time.Duration(seconds=self.ESCAPE_FWD_LAUNCH_MAX_SEC)
            if (self._escape_direction > 0 and self.ESCAPE_FWD_LAUNCH_MAX_SEC > 0.0)
            else None)
        self.get_logger().warn(
            f"Escape started (dir={'FWD' if self._escape_direction > 0 else 'REV'})")
        self._publish_gear(
            GearCommand.DRIVE if self._escape_direction > 0 else GearCommand.REVERSE)
        self._publish_reverse_command()
        return True

    def _stop_request_callback(self, msg: Empty) -> None:
        if self._enable_control:
            self.get_logger().warn(f"Stop request received {self._enable_control}")
            self._enable_control = False

    def _wait_until_clock_received(self) -> None:
        if self.use_sim_time:
            self.get_logger().info(f"wait until clock received...")
            rate = self.create_rate(10)
            rate.sleep()
            self.get_logger().info(f">> OK!")

    def _wait_until_message_received(self, message_getter, message_name: str, timeout: float, rate_hz: int = 30) -> None:

        t_start = self.get_clock().now()
        rate = self.create_rate(rate_hz)

        self.get_logger().info(f"wait until {message_name} received...")

        while message_getter() is None:
            now = self.get_clock().now()
            if (now - t_start).nanoseconds > timeout * 1e9:
                self.get_logger().info(f"now: {now}, t_start: {t_start}")
                raise TimeoutError(f"Timeout while waiting for {message_name} message")
            rate.sleep()

        self.get_logger().info(f">> OK!")

    def _wait_until_odom_received(self, timeout: float = 30.) -> None:
        self._wait_until_message_received(lambda: self._odom, 'odometry', timeout)

    def _wait_until_trajectory_received(self, timeout: float = 30.) -> None:
        if self._cfg.reference_path.update_by_topic:
            self._wait_until_message_received(lambda: self._trajectory, 'trajectory', timeout)

    def _publish_mpc_pred_marker(self, x_pred, y_pred):
        pred_marker_array = MarkerArray()
        m_base = Marker()
        m_base.header.frame_id = "map"
        m_base.ns = "mpc_pred"
        m_base.type = Marker.SPHERE
        m_base.action = Marker.ADD
        m_base.pose.position.z = 0.0
        m_base.scale = Vector3(x=0.5, y=0.5, z=0.5)
        m_base.color = self._pred_marker_color
        for i in range(len(x_pred)):
            m = copy.deepcopy(m_base)
            m.id = i
            m.pose.position.x = x_pred[i]
            m.pose.position.y = y_pred[i]
            pred_marker_array.markers.append(m) # type: ignore
        self._mpc_pred_pub.publish(pred_marker_array)
        self._mpc_pred_pub_dummy.publish(pred_marker_array)

    def _publish_ref_path_marker(self, ref_path: ReferencePath):
        WP_SPHERE_ENABLED = False

        ref_path_marker_array = MarkerArray()

        m_base = Marker()
        m_base.header.frame_id = "map"
        m_base.ns = "ref_path"
        m_base.type = Marker.LINE_STRIP
        m_base.action = Marker.ADD
        m_base.pose.position.z = 0.0
        m_base.scale.x = 0.2
        m_base.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=0.7)

        for i in range(len(ref_path.waypoints) - 1):
            m = copy.deepcopy(m_base)
            m.id = i
            start = Point()
            start.x = ref_path.waypoints[i].x
            start.y = ref_path.waypoints[i].y
            end = Point()
            end.x = ref_path.waypoints[i + 1].x
            end.y = ref_path.waypoints[i + 1].y
            m.points.append(start) # type: ignore
            m.points.append(end) # type: ignore
            ref_path_marker_array.markers.append(m) # type: ignore

        if WP_SPHERE_ENABLED:
            spheres = Marker()
            spheres.header.frame_id = "map"
            spheres.ns = "ref_path_point"
            spheres.type = Marker.SPHERE_LIST
            spheres.action = Marker.ADD
            radius = 0.2
            spheres.scale = Vector3(x=radius, y=radius, z=radius)
            spheres.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.7)
            for i in range(len(ref_path.waypoints) - 1):
                p = Point()
                p.x = ref_path.waypoints[i].x
                p.y = ref_path.waypoints[i].y
                p.z = 0.
                spheres.points.append(p) #type: ignore
            ref_path_marker_array.markers.append(spheres) # type: ignore

        self._ref_path_pub.publish(ref_path_marker_array)
        self._ref_path_pub_dummy.publish(ref_path_marker_array)

    # 参照経路の再構築間隔。
    # 【重要・2026-07-28】ここは以前 `self._loop % 100 == 0` の固定間隔だった。制御ループの
    # 実測は3台走行で約16Hz（config上は40Hz）なので、実に約6秒に1回しか更新されない。
    # ところが bt_navigator の横オフセット（追い越し・回避）が MPC に届く経路はこの
    # 再構築だけであり、追い越しマニューバは maneuver_length=7m を約5.75m/sで通過する
    # ＝約1.2秒で終わる。つまりマニューバは MPC がオフセット経路を一度も見ないうちに
    # 終わっていた。実測でも指令 applied_offset=0.90m に対し実際の横移動は
    # ego_lat_from_base=0.05m しかなく、前走車との実クリアランスは0.02〜0.20m。
    # 追い越しに着手しても横に出ないまま接近し、緊急停止するしかなくなっていた。
    #
    # かといって毎tick再構築はできない（compute_speed_profile込みで制御周期を食う）。
    # そこで「軌道が実際に変化したときだけ即座に再構築する」方式にする。bt_navigator が
    # 平常時に流すのは素通しのベース軌道なので、オフセットが動いていない間は再構築が
    # 走らず従来どおりコストゼロ。マニューバ中だけ最短 REBUILD_MIN_LOOPS 間隔で追従する。
    REBUILD_MIN_LOOPS = 4          # 変化検知後でもこの間隔より速くは再構築しない
    REBUILD_FALLBACK_LOOPS = 100   # 変化が無くても定期的に引き直す（従来の間隔）
    REBUILD_MOVE_THRESHOLD = 0.05  # [m] これ以上ずれたら「変化した」とみなす

    def _should_rebuild_reference_path(self) -> bool:
        if not self._cfg.reference_path.update_by_topic: # type: ignore
            return False
        traj = self._trajectory
        if traj is None or not traj.points:
            return False

        since_last = self._loop - self._last_rebuild_loop
        if since_last < self.REBUILD_MIN_LOOPS:
            return False
        if since_last >= self.REBUILD_FALLBACK_LOOPS:
            self._last_rebuild_loop = self._loop
            return True

        # 軌道の代表点をいくつか拾い、前回再構築したときの位置と比べる。全点を比較すると
        # それ自体が重いので、先頭・中間・末尾付近の3点で十分（横オフセットは区間全体へ
        # 焼き込まれるため、どこか1点が動けば必ずこの3点のいずれかが動く）。
        n = len(traj.points)
        sample_idx = (0, n // 2, n - 1)
        sample = tuple(
            (traj.points[i].pose.position.x, traj.points[i].pose.position.y)
            for i in sample_idx)

        if self._last_rebuild_sample is None or len(self._last_rebuild_sample) != len(sample):
            self._last_rebuild_sample = sample
            self._last_rebuild_loop = self._loop
            return True

        moved = max(
            math.hypot(a[0] - b[0], a[1] - b[1])
            for a, b in zip(sample, self._last_rebuild_sample))
        if moved < self.REBUILD_MOVE_THRESHOLD:
            return False

        self._last_rebuild_sample = sample
        self._last_rebuild_loop = self._loop
        return True

    def _update_reference_path_from_topic(self) -> None:
        if self._cfg.reference_path.update_by_topic: # type: ignore
            new_referece_path = self._create_reference_path_from_autoware_trajectory(self._trajectory)
            if new_referece_path is not None:
                # A freshly constructed ReferencePath has path_constraints=None, and
                # MPC.__init__ only populates it for the path that existed back then.
                # MPC._init_problem() indexes into it on every tick, so it has to be
                # repopulated on every rebuild or the controller dies with
                # "'NoneType' object is not subscriptable".
                #
                # 【条件を外した・2026-08-07 実測で修正】ここは長らく
                # `if not self._mpc.use_obstacle_avoidance:` で囲まれていた。当時は
                # 障害物回避ONのとき占有格子のレイキャストがコリドーを作っていたので
                # 静的値が不要だったためである。その経路(update_path_constraints)を
                # 削除し、コリドーは**常に**この静的値から始めて他車ぶんを引く方式に
                # したので、囲みは誤りになった。
                # 外し忘れた結果、use_obstacle_avoidance=true にした追い越しA/Bで
                # mpc_controller が 'NoneType' object is not subscriptable で即死し、
                # 車が1mも進まなかった（実測 run 20260807-204320: 総進行 -1m、0周）。
                # ⚠️ MPC.__init__ と update_N 側の同じ囲みは外してあったが、**ここだけ
                #    残っていた**。経路は update_by_topic で毎回作り直されるので、
                #    起動直後だけ動いて経路が差し替わった瞬間に落ちる。
                new_referece_path.update_simple_path_constraints(
                    self._mpc.N, self._car.safety_margin)
                self._car.reference_path = new_referece_path
                # Keep self._reference_path pointing at the path actually being driven.
                # It used to keep referencing the original CSV-built path, so the
                # per-tick set_v_ref() below was writing v_ref onto a dead object.
                self._reference_path = new_referece_path
                self._car.update_reference_path(self._car.reference_path)
                self._snapshot_v_ref()

    def _publish_free_space(self, pose) -> None:
        """車体を中心に放射状のレイを飛ばし、塞がれるまでの距離[m]を配る。

        占有格子は 1=空き / 0=占有。ループで回すと 8本×160点の w2m 呼び出しが
        毎tick入って制御周期を削るため、全点を一括で添字に落として最初の occupied を
        探す（制御周期は壁ペナルティを作る隠れ変数なので、ここは削れない）。

        ⚠️ **他車が含まれるのは free_space_includes_rivals が true のときだけ**。
        既定では壁しか当たらない。理由と、受け手 bt_navigator 側の対になる設定に
        ついては _update_obstacles() の docstring を読むこと。
        """
        if self._map is None or self._loop % self.FREE_SPACE_EVERY_N != 0:
            return
        data = self._map.data
        h, w = data.shape
        res = self._map.resolution
        ox, oy = self._map.origin[0], self._map.origin[1]
        steps = np.arange(self.FREE_SPACE_STEP_M,
                          self.FREE_SPACE_MAX_M + self.FREE_SPACE_STEP_M,
                          self.FREE_SPACE_STEP_M)
        ang = pose.theta + np.radians(np.array(self.FREE_SPACE_ANGLES_DEG))
        px = pose.x + np.cos(ang)[:, None] * steps[None, :]
        py = pose.y + np.sin(ang)[:, None] * steps[None, :]
        col = ((px - ox) / res + 0.5).astype(int)
        row = ((h - 1) - (py - oy) / res + 0.5).astype(int)
        inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        blocked = ~inside
        blocked[inside] |= (data[row[inside], col[inside]] == 0)
        # 各レイで最初に塞がれた添字。塞がれなければ最大距離。
        first = np.where(blocked.any(axis=1), blocked.argmax(axis=1), len(steps) - 1)
        msg = Float32MultiArray()
        msg.data = [float(steps[i]) for i in first]
        self._free_space_pub.publish(msg)

    def _update_obstacles(self) -> None:
        """他車を占有格子へ焼き込む。**用途は /localization/free_space だけ**。

        【use_obstacle_avoidance から切り離した・2026-08-07】
        以前ここは use_obstacle_avoidance 配下にあった。当時はコリドーが占有格子の
        レイキャスト (update_path_constraints) から作られており、焼き込みが必須だった
        ためである。その経路は削除し、コリドーは他車の円を法線軸へ射影して引く方式
        (ReferencePath.subtract_obstacles) になったので、**コリドーはもう格子を見ない**。

        残る消費者は _publish_free_space() が配る /localization/free_space のみ。
        ところがその受け手である bt_navigator は、実質これを使っていない:

          - bt_navigator の脱出方向は action_nodes.cpp で room_left/room_right から
            決まるが、測定値を採用するのは param `use_measured_free_space` > 0.5 の
            ときだけで、**既定は 0.0**（racing.yaml に記載もない）。
          - したがって参照線ベースの投影が使われ続ける。bt_navigator 自身のコメントが
            「物理的に広い側を当てられたのは 47%(41/87) ＝コイン投げと同じ」と実測を
            記録している。実走ログの「左の空き97.70m / 右の空き97.70m」がその値で、
            格子版は FREE_SPACE_MAX_M=8.0 が上限なので別物だと分かる。

        つまり焼き込みは、二重に無効化された経路のために **V2X メッセージあたり
        2.14ms**（reset_map + add_obstacles、実測60円）を払っていた。制御周期は
        壁ペナルティを作る隠れ変数なので、既定では焼かない。

        有効にするときは **bt_navigator の use_measured_free_space と対で**上げること。
        片方だけ上げても意味がない（焼かなければ free_space は壁だけ、使わなければ
        焼いても捨てられる）。

        ⚠️ reset_dynamic_constraints() の呼び出しはここから外した。あれが更新する
        wp.ub_sm / wp.lb_sm は削除した update_path_constraints() が tick をまたいで
        使っていたラッチで、**いまはどこからも読まれない**（wp.dynamic_border_cells も
        matplotlib の show() だけ）。
        """
        if self.FREE_SPACE_INCLUDES_RIVALS and self._obstacles_updated:
            self._obstacles_updated = False
            self._map.reset_map()
            filtered_dynamic = self._filter_obstacles_to_corridor(self._dynamic_obstacles)
            self._map.add_obstacles(self._static_obstacles + filtered_dynamic)

    def _is_colliding(self, now) -> bool:
        if self._last_colliding_time is None:
            return False
        elapsed_from_last_colliding = (now - self._last_colliding_time).nanoseconds / 1e9
        return elapsed_from_last_colliding < 5.0

    def _snapshot_v_ref(self) -> None:
        """Keep the curvature-based speed profile so the per-tick cap cannot erase it."""
        self._base_v_ref = [wp.v_ref for wp in self._reference_path.waypoints]

    def _update_ref_vel_from_configulator(self) -> None:
        # NOTE: despite the names, these are m/s — kmh_to_m_per_sec() converts the km/h
        # table value and self._mpc_cfg.v_max is m/s (see create_mpc()).
        if self._ref_vel_configulator is not None:
            ref_vel_mps = self._ref_vel_configulator.get_ref_vel(self._mpc.model.wp_id)
            ref_vel_kmph = min(
                kmh_to_m_per_sec(ref_vel_mps),
                self._mpc_cfg.v_max)
        else:
            ref_vel_kmph = self._mpc_cfg.v_max

        # Honour the ceiling the planner put on the trajectory (bt_navigator's overtake /
        # escape / stop speeds). Without this the planner cannot slow the car down at all.
        if self._trajectory_speed_cap is not None:
            ref_vel_kmph = min(ref_vel_kmph, self._trajectory_speed_cap)

        if self._ref_vel_configulator is not None or self._trajectory_speed_cap is not None:
            self._mpc.update_v_max(ref_vel_kmph)
            # 【重要】ここで全waypointを単一値で埋めると、compute_speed_profile が
            # a_min/a_max/ay_max を守って作った曲率ベースのプロファイル（カーブ手前の
            # 減速を含む）が毎tick破壊され、速度がフラットになる。実測でも同じ ay_max の
            # 理論ラップ49.3sに対し実走61sと12秒乖離していた。プロファイルは保持し、
            # ゾーン上限・v_max・bt_navigatorの指令を「上限」として被せるだけにする。
            wps = self._reference_path.waypoints
            if len(self._base_v_ref) != len(wps):
                self._snapshot_v_ref()
            v_ref: List[float] = [min(base, ref_vel_kmph) for base in self._base_v_ref]

            # 【前進の下限・2026-08-08】上の cap は bt_navigator の減速指令を通す口で、
            # 追従層や緊急停止が 0 を出すとここが 0 になり車は止まる。止まると復帰に
            # 15秒かかる（[[stopping_costs_15_seconds]]: 全開でも実加速 0.36〜0.58m/s²）
            # ので、下限を課して「減速はするが止まりはしない」に倒す。
            #
            # ⚠️ **ここに入れること。MPC の出力 u[0] に後付けしてはいけない。**
            # 一度 _control() の末尾で u[0] を下から丸めたところ、車は壁へ直進して
            # 1周もできなかった（実測 run 20260808-195316）。MPC は速度と操舵を同時に
            # 解いており、停止付近では QP が退化して操舵が意味を持たない
            # （[[mpc_stops_and_diverges]]: v_ref 小で 1/v^2 が爆発）。そこへ外から
            # 速度だけ差し込むと、でたらめな舵のまま前進する。v_ref に入れれば QP は
            # その速度で解き直すので、操舵と整合する。
            #
            # ⚠️ 曲率ベースのプロファイルは壊さない。この線の v_ref の最小は約8.8m/s
            #    （sqrt(ay_max/kappa_max) = sqrt(18/0.229)）なので、清走ではこの下限は
            #    一度も効かない。効くのは他車で絞られたときだけ。
            # ⚠️ 脱出中(_reverse_active)は除外する。低速の切り返しと後退が手段そのもの。
            if self._min_forward_mps > 0.0 and not self._reverse_active:
                v_ref = [max(v, self._min_forward_mps) for v in v_ref]

            self._reference_path.set_v_ref(v_ref)

    def _override_command_if_control_disabled(self, u, dt: float) -> None:
        if not self._enable_control:
            last_v_cmd = self._last_u[0]
            if last_v_cmd < 0.5:
                u[0] = 0.0
            else:
                decel_v = last_v_cmd + self._mpc_cfg.a_min * dt
                u[0] = np.clip(decel_v, 0.0, self._mpc_cfg.v_max)

    def _compute_acceleration_command(self, u, v: float, max_delta: float) -> Tuple[float, bool]:
        """Returns (acc, bug_acc_enabled)."""
        if self.USE_BUG_ACC:
            def deg2rad(deg):
                return deg * np.pi / 180.0

            if abs(v) > kmh_to_m_per_sec(44.0) or \
             (abs(v) > kmh_to_m_per_sec(38.0) and abs(max_delta) > deg2rad(12.0)):
                self._pred_marker_color = RED
                return self._mpc_cfg.a_min / 3.0 * 2.0, False
            elif abs(v) > kmh_to_m_per_sec(41.0) or abs(u[1]) > deg2rad(10.0):
                self._pred_marker_color = YELLOW
                return self._mpc_cfg.a_max, False
            else:
                self._pred_marker_color = CYAN
                return 500.0, True
        else:
            acc = self.KP * (u[0] - v)
            return np.clip(acc, self._mpc_cfg.a_min, self._mpc_cfg.a_max), False

    @staticmethod
    def _low_pass(last_value: float, new_value: float, gain: float) -> float:
        return last_value + (new_value - last_value) * gain

    def _apply_filters(self, acc: float, u) -> float:
        """Low-pass filters acc/steer, updates _last_acc/_last_u, returns filtered acc."""
        acc = self._low_pass(self._last_acc, acc, self._mpc_cfg.accel_low_pass_gain)
        u[1] = self._low_pass(self._last_u[1], u[1], self._mpc_cfg.steer_low_pass_gain)

        self._last_acc = acc
        self._last_u[0] = u[0]
        self._last_u[1] = u[1]
        return acc

    def _publish_and_log(self, now, t: float, u, acc: float, bug_acc_enabled: bool, is_colliding: bool) -> None:
        self._publish_control_command(now, u, acc, bug_acc_enabled)

        self._sim_logger.log(self._car, u, t)
        self._sim_logger.plot_animation(t, self._loop, self._current_laps, self._lap_times, is_colliding, u, self._mpc, self._car)

        # 約 0.25 秒ごとに予測結果を表示
        if (self._mpc.current_prediction is not None) and (self._loop % (self._mpc_cfg.control_rate // 4) == 0):
            self._publish_mpc_pred_marker(self._mpc.current_prediction[0], self._mpc.current_prediction[1]) # type: ignore

    def _control(self):
        now = self.get_clock().now()
        t = (now - self._t_start).nanoseconds / 1e9
        dt = (now - self._last_t).nanoseconds / 1e9

        self._last_t = now
        self._loop += 1

        # record and print execution stats
        if self.use_stats:
            self._stats.record()

        self._control_rate.sleep()

        # セレクタ構成では要求ギアを毎tick流し直す（_publish_gear のコメント参照）。
        # 抑止していない構成では即 return するので挙動は変わらない。
        self._republish_gear_relay()
        # 車へ実際に出ている指令の取り込みも、コールバックではなくここで行う
        # （_on_executed_command のコメント参照）。購読が無い構成では何もしない。
        self._apply_executed_command()

        if self._should_rebuild_reference_path():
            self._update_reference_path_from_topic()

        self._update_obstacles()

        is_colliding = self._is_colliding(now)

        pose = odom_to_pose_2d(self._odom) # type: ignore
        v = self._odom.twist.twist.linear.x

        self._car.update_states(pose.x, pose.y, pose.theta)

        # 脱出中こそ要る値なので、下の early return より前で配る。
        self._publish_free_space(pose)

        # bt_navigator's stuck escape backs the car up first. While that runs it owns the
        # control output, so skip the MPC entirely — publishing both would put two
        # conflicting commands per cycle on /control/command/control_cmd.
        if self._update_reverse_escape(now, pose):
            return

        # MPPI が運転している間は解かない（上の脱出はここより前なので必ず実行される）。
        if self._mppi_owns_output():
            return

        with self._stats.time_block("control"):
            u, max_delta = self._mpc.get_control()

        # 【内訳を出す・2026-08-08】"control" 一括では QP の構築・求解・再試行の
        # どれが重いのか分からず、N やソルバ設定を振っても何が効いたか判定できない。
        # get_control() が積んだ内訳を吸い上げ、窓ごとの平均と最悪を出す。
        self._accumulate_mpc_timing()

        self._update_ref_vel_from_configulator()

        # override by brake command if control is disabled
        self._override_command_if_control_disabled(u, dt)

        if len(u) == 0:
            self.get_logger().error("No control signal", throttle_duration_sec=1)
            u = [0.0, 0.0]

        acc, bug_acc_enabled = self._compute_acceleration_command(u, v, max_delta)

        # apply low pass filter to control signal
        acc = self._apply_filters(acc, u)

        # update car state (use v for feedback actual speed)
        self._car.drive([v, u[1]])

        # Publish control command and log states
        self._publish_and_log(now, t, u, acc, bug_acc_enabled, is_colliding)

    def _accumulate_mpc_timing(self) -> None:
        """get_control() の内訳[ms]を窓で集計してログに出す。

        出力例:
            ⏱️ MPC内訳(100tick) 合計 平均22.4/最悪232.3ms |
               pre 0.4/1.1  init 8.1/19.2  solve 12.6/41.0  relax 1.3/180.5 |
               QP構築 1.02回/tick 求解 1.02回/tick | 再試行が起きたtick 3.0%
        `relax` が大きければ再試行ループ（最大5回の組み直し＋求解）が犯人、
        `init` が大きければ QP の構築、`solve` が大きければソルバそのもの。
        """
        snap = self._mpc.timing_snapshot()
        if not hasattr(self, "_mpc_timing_win"):
            self._mpc_timing_win = []
        self._mpc_timing_win.append(snap)
        if len(self._mpc_timing_win) < 100:
            return
        w = self._mpc_timing_win
        self._mpc_timing_win = []
        # ⚠️ lin/asm/setup は _init_problem の中で積んでいる内訳、relax は
        #    「再試行に費やした _init_problem+solve の合計」で **同じ時間を含む**。
        #    合計に両方を足すと二重計上になるので、合計は内訳側だけで取り、
        #    relax は「そのうち再試行由来がどれだけか」の注記として別に出す。
        keys = ("pre", "lin", "asm", "setup", "solve")
        tot = [sum(s[k] for k in keys) for s in w]
        parts = "  ".join(
            "%s %.1f/%.1f" % (k, sum(s[k] for s in w) / len(w), max(s[k] for s in w))
            for k in keys)
        parts += "  (うち再試行 %.1f/%.1f)" % (
            sum(s["relax"] for s in w) / len(w), max(s["relax"] for s in w))
        n_relax = sum(1 for s in w if s["relax"] > 0.0)
        self.get_logger().info(
            "⏱️ MPC内訳(%dtick) 合計 平均%.1f/最悪%.1fms | %s | "
            "QP構築 %.2f回/tick 求解 %.2f回/tick | 再試行が起きたtick %.1f%% | "
            "記号解析 %d回 / 値更新 %d回（累積）"
            % (len(w), sum(tot) / len(w), max(tot), parts,
               sum(s["n_init"] for s in w) / len(w),
               sum(s["n_solve"] for s in w) / len(w),
               100.0 * n_relax / len(w),
               w[-1]["n_setup"], w[-1]["n_update"]))

    def run(self) -> None:
        self._wait_until_clock_received()
        self._wait_until_odom_received()
        self._wait_until_trajectory_received()

        # initialize car states
        pose = odom_to_pose_2d(self._odom) # type: ignore
        self._car.update_states(pose.x, pose.y, pose.theta)
        self._car.update_reference_path(self._car.reference_path)

        if self._ref_vel_configulator is None:
            self._publish_ref_path_marker(self._car.reference_path)

        self._pred_marker_color = CYAN

        # initialize control states
        self._control_rate = self.create_rate(self._mpc_cfg.control_rate)
        self._sim_logger = SimulationLogger(
            self.get_logger(),
            self._car.temporal_state.x, self._car.temporal_state.y, self._cfg.sim_logger.animation_enabled, self.SHOW_PLOT_ANIMATION, self.PLOT_RESULTS, self.ANIMATION_INTERVAL) # type: ignore

        self._loop = 0
        self._last_acc = 0.0
        self._last_u = np.array([0.0, 0.0])
        self._t_start = self.get_clock().now()
        self._last_t = self._t_start

        self.get_logger().info("----------------------")
        self.get_logger().info("START!")
        self.get_logger().info("----------------------")

        # 【1tickの例外でノードごと死なせない・2026-07-28】
        # 以前はここが素の self._control() で、get_control() 内の一度の例外が
        # そのまま main まで抜けて mpc_controller が終了していた。制御が止まれば
        # 追い越しどころか後退もできず、その車はレースの残り全部を失う。実際に
        # N を走行中に変更した際の配列長不整合で3台とも停止した（run 20260728-203156）。
        # 一過性の数値エラーでレースを終わらせないため、tick単位で握って走り続ける。
        # 連続して失敗し続ける場合だけ、状態が壊れているとみなして諦める。
        consecutive_failures = 0
        MAX_CONSECUTIVE_FAILURES = 50
        while rclpy.ok() and (not self._sim_logger.stop_requested()):
            try:
                self._control()
                consecutive_failures = 0
            except Exception as e:  # noqa: BLE001 制御ループは何があっても回し続ける
                consecutive_failures += 1
                self.get_logger().error(
                    f"control tick failed ({consecutive_failures}/{MAX_CONSECUTIVE_FAILURES}): "
                    f"{type(e).__name__}: {e}",
                    throttle_duration_sec=1.0)
                if consecutive_failures >= MAX_CONSECUTIVE_FAILURES:
                    self.get_logger().fatal(
                        "control tick failed too many times in a row; giving up.")
                    raise
                # 落ちた tick では指令を出さない。前回指令が保持されるより安全側に、
                # 減速を促すゼロ加速の指令だけ出しておく。
                try:
                    hold = self._create_ackerman_control_command(
                        self.get_clock().now(), [0.0, self._last_u[1]], 0.0, False)
                    self._command_pub.publish(hold)
                except Exception:
                    pass

    def stop(self):
        # Wait for stopping
        self.get_logger().warn("----------------------")
        self.get_logger().warn("Stopping...")
        self.get_logger().warn("----------------------")
        timeout_time = self.get_clock().now() + rclpy.time.Duration(seconds=5)
        while self._odom.twist.twist.linear.x > 0.1 and self.get_clock().now() < timeout_time:
            self._enable_control = False
            self._control()

        # Publish zero command to stop the car completely
        zero_cmd = self._create_ackerman_control_command(self.get_clock().now(), [0.0, 0.0], 0.0, False)
        self._command_pub.publish(zero_cmd)

        self.get_logger().warn(">> Stop Completed!")

        # show results
        self._sim_logger.show_results(self._current_laps, self._lap_times, self._car)

    @classmethod
    def in_pkg_share(cls, file_path: str) -> str:
        return cls.PKG_PATH + file_path
