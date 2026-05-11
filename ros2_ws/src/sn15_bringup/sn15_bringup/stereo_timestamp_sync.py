from __future__ import annotations

from collections import deque
from copy import deepcopy

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from sn15_bringup.stereo_sync_core import StampNs, StereoSyncConfig, should_pair


class StereoTimestampSyncNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_stereo_timestamp_sync")
        self.declare_parameter("max_delta_ms", 8.0)
        self.declare_parameter("queue_size", 20)
        self._config = StereoSyncConfig(max_delta_ms=float(self.get_parameter("max_delta_ms").value))
        self._config.validate()
        self._queue_size = max(2, int(self.get_parameter("queue_size").value))
        qos = QoSProfile(depth=self._queue_size, reliability=ReliabilityPolicy.RELIABLE)

        self._left_images: deque[Image] = deque(maxlen=self._queue_size)
        self._right_images: deque[Image] = deque(maxlen=self._queue_size)
        self._left_info: CameraInfo | None = None
        self._right_info: CameraInfo | None = None
        self._pairs = 0

        self._left_image_pub = self.create_publisher(Image, "left_image_out", qos)
        self._right_image_pub = self.create_publisher(Image, "right_image_out", qos)
        self._left_info_pub = self.create_publisher(CameraInfo, "left_camera_info_out", qos)
        self._right_info_pub = self.create_publisher(CameraInfo, "right_camera_info_out", qos)
        self.create_subscription(Image, "left_image_in", self._on_left_image, qos)
        self.create_subscription(Image, "right_image_in", self._on_right_image, qos)
        self.create_subscription(CameraInfo, "left_camera_info_in", self._on_left_info, qos)
        self.create_subscription(CameraInfo, "right_camera_info_in", self._on_right_info, qos)
        self.get_logger().info("SN15 stereo timestamp sync started")

    def _on_left_info(self, msg: CameraInfo) -> None:
        self._left_info = msg

    def _on_right_info(self, msg: CameraInfo) -> None:
        self._right_info = msg

    def _on_left_image(self, msg: Image) -> None:
        self._left_images.append(msg)
        self._try_publish()

    def _on_right_image(self, msg: Image) -> None:
        self._right_images.append(msg)
        self._try_publish()

    def _try_publish(self) -> None:
        if not self._left_images or not self._right_images or self._left_info is None or self._right_info is None:
            return

        best_pair: tuple[int, int] | None = None
        best_delta_ns: int | None = None
        for left_index, left in enumerate(self._left_images):
            left_stamp = _stamp(left)
            for right_index, right in enumerate(self._right_images):
                right_stamp = _stamp(right)
                if not should_pair(left_stamp, right_stamp, self._config):
                    continue
                delta_ns = abs(left_stamp.ns - right_stamp.ns)
                if best_delta_ns is None or delta_ns < best_delta_ns:
                    best_pair = (left_index, right_index)
                    best_delta_ns = delta_ns

        if best_pair is None:
            return

        left_index, right_index = best_pair
        left = self._left_images[left_index]
        right = self._right_images[right_index]
        common_stamp = left.header.stamp if _stamp(left).ns >= _stamp(right).ns else right.header.stamp

        left_out = deepcopy(left)
        right_out = deepcopy(right)
        left_info_out = deepcopy(self._left_info)
        right_info_out = deepcopy(self._right_info)
        left_out.header.stamp = common_stamp
        right_out.header.stamp = common_stamp
        left_info_out.header.stamp = common_stamp
        right_info_out.header.stamp = common_stamp

        self._left_image_pub.publish(left_out)
        self._right_image_pub.publish(right_out)
        self._left_info_pub.publish(left_info_out)
        self._right_info_pub.publish(right_info_out)
        self._drop_through(left_index, right_index)

        self._pairs += 1
        if self._pairs % 150 == 0:
            self.get_logger().info(f"stereo timestamp sync pairs={self._pairs} last_delta_ns={best_delta_ns}")

    def _drop_through(self, left_index: int, right_index: int) -> None:
        for _ in range(left_index + 1):
            self._left_images.popleft()
        for _ in range(right_index + 1):
            self._right_images.popleft()


def _stamp(msg: Image) -> StampNs:
    return StampNs(sec=int(msg.header.stamp.sec), nanosec=int(msg.header.stamp.nanosec))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StereoTimestampSyncNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
