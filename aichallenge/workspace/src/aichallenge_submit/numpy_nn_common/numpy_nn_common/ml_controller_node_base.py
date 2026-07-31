#!/usr/bin/env python3
import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from autoware_auto_control_msgs.msg import AckermannControlCommand


class MLControllerNodeBase(Node):
    """Shared boilerplate for the numpy end-to-end controllers.

    Handles the parts that are identical between PilotNetNode and
    TinyLidarNetNode: the debug/log_interval_sec parameters, the
    AckermannControlCommand publisher, and periodic inference-time logging.
    Subclasses own their own model params, subscription, and callback.
    """

    def __init__(self, node_name: str):
        super().__init__(node_name)

        self.declare_parameter('log_interval_sec', 5.0)
        self.declare_parameter('debug', False)

        self.debug = self.get_parameter('debug').value
        self.log_interval = self.get_parameter('log_interval_sec').value

        self.inference_times = []
        self.last_log_time = self.get_clock().now()

        self.pub_control = self.create_publisher(
            AckermannControlCommand, "/control/command/control_cmd", 1
        )

    @staticmethod
    def best_effort_qos(depth: int = 1) -> QoSProfile:
        return QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
        )

    def publish_control_command(self, accel: float, steer: float) -> None:
        cmd = AckermannControlCommand()
        cmd.stamp = self.get_clock().now().to_msg()
        cmd.longitudinal.acceleration = float(accel)
        cmd.lateral.steering_tire_angle = float(steer)
        self.pub_control.publish(cmd)

    def record_inference_time(self, start_time: float) -> None:
        """Call at the end of a callback (only when self.debug is set) to
        track and periodically log inference latency."""
        duration_ms = (time.monotonic() - start_time) * 1000.0
        self.inference_times.append(duration_ms)
        self._log_performance_metrics()

    def _log_performance_metrics(self):
        """Logs performance metrics at fixed intervals."""
        now = self.get_clock().now()
        elapsed_sec = (now - self.last_log_time).nanoseconds / 1e9

        if elapsed_sec > self.log_interval:
            if self.inference_times:
                avg_time = np.mean(self.inference_times)
                max_time = np.max(self.inference_times)
                fps = 1000.0 / avg_time if avg_time > 0 else 0.0

                self.get_logger().info(
                    f"DEBUG: Avg Inference: {avg_time:.2f}ms ({fps:.2f}Hz) | "
                    f"Max: {max_time:.2f}ms"
                )
                self.inference_times.clear()

            self.last_log_time = now
