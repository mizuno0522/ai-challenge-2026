#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

# インターフェース仕様書に基づくメッセージ型
from geometry_msgs.msg import PoseWithCovarianceStamped
from autoware_vehicle_msgs.msg import VelocityStatus, SteeringStatus
from autoware_control_msgs.msg import LateralCommand, LongitudinalCommand, ControlCmd

class ROSInterface(Node):
    def __init__(self):
        super().__init__('rl_ros_interface_node')

        # スレッドセーフにデータを保持するための内部変数
        self._current_pose = None
        self._current_velocity = 0.0
        self._current_steering = 0.0

        # --- サブスクライバーの定義 ---
        # 1. 自車位置 (GNSS)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/sensing/gnss/pose_with_covariance',
            self._pose_callback,
            10
        )
        # 2. 車両速度
        self.vel_sub = self.create_subscription(
            VelocityStatus,
            '/vehicle/status/velocity_status',
            self._velocity_callback,
            10
        )
        # 3. 実ステアリング角
        self.steer_sub = self.create_subscription(
            SteeringStatus,
            '/vehicle/status/steering_status',
            self._steering_callback,
            10
        )

        # --- パブリッシャーの定義 ---
        # アッカーマン形式の制御コマンド
        self.control_cmd_pub = self.create_publisher(
            ControlCmd,
            '/control/command/control_cmd',
            10
        )

        self.get_logger().info("ROSInterface initialized successfully.")

    # --- コールバック関数群 (常に最新の値を上書き保存) ---
    def _pose_callback(self, msg):
        # msg.pose.pose が geometry_msgs/Pose 型 (position, orientationを持つ)
        self._current_pose = msg.pose.pose

    def _velocity_callback(self, msg):
        # 進行方向の速度 (longitudinal_velocity) を取得
        self._current_velocity = msg.longitudinal_velocity

    def _steering_callback(self, msg):
        # 実タイヤ角 (steering_tire_angle) を取得
        self._current_steering = msg.steering_tire_angle

    # --- 環境(Gymnasium)側からデータを安全に抜くためのゲッター ---
    def get_latest_pose(self):
        return self._current_pose

    def get_latest_velocity(self):
        return self._current_velocity

    def get_latest_steering(self):
        return self._current_steering

    # --- 制御コマンドの送信 ---
    def publish_control_cmd(self, target_speed: float, target_steering: float):
        """AIが決定した目標速度と目標ステアリングを組み立ててAWSIMに送信"""
        msg = ControlCmd()
        
        # タイムスタンプの設定
        msg.stamp = self.get_clock().now().to_msg()
        
        # 横方向制御（ステアリング）
        lateral = LateralCommand()
        lateral.stamp = msg.stamp
        lateral.steering_tire_angle = target_steering
        msg.lateral = lateral

        # 縦方向制御（速度）
        longitudinal = LongitudinalCommand()
        longitudinal.stamp = msg.stamp
        longitudinal.speed = target_speed
        # 加速度を固定値（あるいは適当な制御値）として与える場合はここを設定
        longitudinal.acceleration = 2.0  
        msg.longitudinal = longitudinal

        # トピックの配信
        self.control_cmd_pub.publish(msg)
