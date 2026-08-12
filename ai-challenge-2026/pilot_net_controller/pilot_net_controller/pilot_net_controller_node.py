#!/usr/bin/env python3
import time
import numpy as np
import cv2

import rclpy
from sensor_msgs.msg import Image

from numpy_nn_common.ml_controller_node_base import MLControllerNodeBase
from pilot_net_controller_core import PilotNetCore


class PilotNetNode(MLControllerNodeBase):
    """ROS 2 Node for PilotNet autonomous driving control.

    Subscribes to camera Image messages, processes them using PilotNetCore,
    and publishes AckermannControlCommand messages.
    """

    def __init__(self):
        super().__init__('pilot_net_node')

        # --- Parameter Declaration ---
        self.declare_parameter('model.image_height', 256)
        self.declare_parameter('model.image_width', 384)
        self.declare_parameter('model.output_dim', 2)
        self.declare_parameter('model.ckpt_path', '')
        self.declare_parameter('acceleration', 0.1)
        self.declare_parameter('control_mode', 'ai')
        self.declare_parameter('model.color_space', 'rgb')

        self.declare_parameter('model.crop_top_ratio', 0.0)
        self.declare_parameter('model.crop_bottom_ratio', 0.0)

        # --- Initialization ---
        image_height = self.get_parameter('model.image_height').value
        image_width = self.get_parameter('model.image_width').value
        output_dim = self.get_parameter('model.output_dim').value
        ckpt_path = self.get_parameter('model.ckpt_path').value
        acceleration = self.get_parameter('acceleration').value
        control_mode = self.get_parameter('control_mode').value
        color_space = self.get_parameter('model.color_space').value
        crop_top_ratio = self.get_parameter('model.crop_top_ratio').value
        crop_bottom_ratio = self.get_parameter('model.crop_bottom_ratio').value

        try:
            self.core = PilotNetCore(
                image_height=image_height,
                image_width=image_width,
                output_dim=output_dim,
                ckpt_path=ckpt_path,
                acceleration=acceleration,
                control_mode=control_mode,
                color_space=color_space,
                crop_top_ratio=crop_top_ratio,
                crop_bottom_ratio=crop_bottom_ratio,
            )
            self.get_logger().info(
                f"Core initialized. Image: {image_height}x{image_width}, "
                f"ColorSpace: {color_space}, "
                f"Crop: top={crop_top_ratio}/bottom={crop_bottom_ratio}, "
                f"OutputDim: {output_dim}, Mode: {control_mode}"
            )
        except Exception as e:
            self.get_logger().error(f"Failed to initialize core logic: {e}")
            raise

        # --- Communication Setup ---
        self.sub_image = self.create_subscription(
            Image, "/image_raw", self.image_callback, self.best_effort_qos()
        )

        self.get_logger().info("PilotNetNode is ready.")

    def image_callback(self, msg: Image):
        """Callback for Image subscription."""
        start_time = time.monotonic()

        # 1. Convert ROS Image to NumPy array
        image = self._image_msg_to_numpy(msg)
        if image is None:
            return

        # 2. Process via Core Logic
        accel, steer = self.core.process(image)

        # 3. Publish Command
        self.publish_control_command(accel, steer)

        # 4. Debug Logging
        if self.debug:
            self.record_inference_time(start_time)

    def _image_msg_to_numpy(self, msg: Image) -> np.ndarray:
        """Converts a ROS Image message to a NumPy array (H, W, 3) RGB uint8."""
        try:
            # Get raw data as numpy array
            if msg.encoding == 'bgr8':
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            elif msg.encoding == 'rgb8':
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3).copy()
            elif msg.encoding == 'bgra8':
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                img = cv2.cvtColor(img, cv2.COLOR_BGRA2RGB)
            elif msg.encoding == 'rgba8':
                img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
                img = cv2.cvtColor(img, cv2.COLOR_RGBA2RGB)
            else:
                self.get_logger().warn(f"Unsupported image encoding: {msg.encoding}", throttle_duration_sec=5.0)
                return None
            return img
        except Exception as e:
            self.get_logger().error(f"Image conversion failed: {e}", throttle_duration_sec=5.0)
            return None


def main(args=None):
    rclpy.init(args=args)
    node = PilotNetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
