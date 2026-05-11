from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo

from sn15_bringup.camera_info_sanitizer_core import CameraInfoSanitizerConfig, sanitized_distortion


class CameraInfoSanitizerNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_camera_info_sanitizer")
        self.declare_parameter("max_distortion_coefficients", 8)
        self.declare_parameter("distortion_model", "")
        self._config = CameraInfoSanitizerConfig(
            max_distortion_coefficients=int(self.get_parameter("max_distortion_coefficients").value),
            distortion_model=str(self.get_parameter("distortion_model").value),
        )
        self._config.validate()
        camera_info_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._publisher = self.create_publisher(CameraInfo, "camera_info_out", camera_info_qos)
        self._subscription = self.create_subscription(CameraInfo, "camera_info_in", self._on_camera_info, camera_info_qos)
        self._frames = 0
        self.get_logger().info("SN15 camera info sanitizer started")

    def _on_camera_info(self, msg: CameraInfo) -> None:
        sanitized = CameraInfo()
        sanitized.header = msg.header
        sanitized.height = msg.height
        sanitized.width = msg.width
        sanitized.distortion_model = self._config.distortion_model or msg.distortion_model
        sanitized.d = list(sanitized_distortion(tuple(msg.d), self._config))
        sanitized.k = msg.k
        sanitized.r = msg.r
        sanitized.p = msg.p
        sanitized.binning_x = msg.binning_x
        sanitized.binning_y = msg.binning_y
        sanitized.roi = msg.roi
        self._publisher.publish(sanitized)

        self._frames += 1
        if self._frames == 1 and len(msg.d) != len(sanitized.d):
            self.get_logger().info(
                f"camera info distortion coefficients trimmed from {len(msg.d)} to {len(sanitized.d)}"
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CameraInfoSanitizerNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
