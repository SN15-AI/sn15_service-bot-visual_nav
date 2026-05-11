from __future__ import annotations

from copy import deepcopy
from time import monotonic

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from stereo_msgs.msg import DisparityImage


class DisparityBaselinePatchNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_disparity_baseline_patch")
        self.declare_parameter("fallback_baseline_m", 0.075)
        self.declare_parameter("min_valid_baseline_m", 0.01)
        self.declare_parameter("max_valid_baseline_m", 0.20)
        self.declare_parameter("max_depth_m", 10.0)
        self.declare_parameter("publish_depth", True)
        self.declare_parameter("warn_period_s", 2.0)
        self._left_info: CameraInfo | None = None
        self._right_info: CameraInfo | None = None
        self._last_warn_s = 0.0
        self._patched_count = 0
        self._pub = self.create_publisher(DisparityImage, "disparity_out", qos_profile_sensor_data)
        self._depth_pub = self.create_publisher(Image, "depth_out", qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "left_camera_info", self._on_left_info, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "right_camera_info", self._on_right_info, qos_profile_sensor_data)
        self.create_subscription(DisparityImage, "disparity_in", self._on_disparity, qos_profile_sensor_data)
        self.get_logger().info("SN15 disparity baseline patch started")

    def _on_left_info(self, msg: CameraInfo) -> None:
        self._left_info = msg

    def _on_right_info(self, msg: CameraInfo) -> None:
        self._right_info = msg

    def _on_disparity(self, msg: DisparityImage) -> None:
        baseline = _valid_baseline(float(msg.t), self._min_baseline, self._max_baseline)
        if baseline is None:
            baseline = _baseline_from_camera_info(self._left_info, self._right_info, self._min_baseline, self._max_baseline)
        if baseline is None:
            baseline = _valid_baseline(self._fallback_baseline, self._min_baseline, self._max_baseline)
        if baseline is None:
            self._warn("dropping disparity: no valid stereo baseline available")
            return

        patched = deepcopy(msg)
        if _valid_baseline(float(patched.t), self._min_baseline, self._max_baseline) is None:
            patched.t = float(baseline)
            self._patched_count += 1
            if self._patched_count == 1:
                self.get_logger().info(f"patched first disparity baseline to {patched.t:.4f} m")
        self._pub.publish(patched)
        if bool(self.get_parameter("publish_depth").value):
            try:
                self._depth_pub.publish(_depth_image_from_disparity(patched, float(self.get_parameter("max_depth_m").value)))
            except ValueError as exc:
                self._warn(f"dropping disparity depth conversion: {exc}")

    @property
    def _fallback_baseline(self) -> float:
        return float(self.get_parameter("fallback_baseline_m").value)

    @property
    def _min_baseline(self) -> float:
        return float(self.get_parameter("min_valid_baseline_m").value)

    @property
    def _max_baseline(self) -> float:
        return float(self.get_parameter("max_valid_baseline_m").value)

    def _warn(self, message: str) -> None:
        now_s = monotonic()
        if now_s - self._last_warn_s >= float(self.get_parameter("warn_period_s").value):
            self._last_warn_s = now_s
            self.get_logger().warn(message)


def _baseline_from_camera_info(
    left: CameraInfo | None,
    right: CameraInfo | None,
    min_baseline_m: float,
    max_baseline_m: float,
) -> float | None:
    if left is not None and right is not None and left.p[0] != 0.0 and right.p[0] != 0.0:
        left_tx_m = float(left.p[3]) / float(left.p[0])
        right_tx_m = float(right.p[3]) / float(right.p[0])
        baseline = abs(right_tx_m - left_tx_m)
        valid = _valid_baseline(baseline, min_baseline_m, max_baseline_m)
        if valid is not None:
            return valid
    if left is not None and left.p[0] != 0.0:
        valid = _valid_baseline(abs(float(left.p[3]) / float(left.p[0])), min_baseline_m, max_baseline_m)
        if valid is not None:
            return valid
    if right is not None and right.p[0] != 0.0:
        return _valid_baseline(abs(float(right.p[3]) / float(right.p[0])), min_baseline_m, max_baseline_m)
    return None


def _valid_baseline(value_m: float, min_baseline_m: float, max_baseline_m: float) -> float | None:
    if min_baseline_m <= abs(value_m) <= max_baseline_m:
        return abs(value_m)
    return None


def _depth_image_from_disparity(msg: DisparityImage, max_depth_m: float) -> Image:
    if msg.image.encoding != "32FC1":
        raise ValueError(f"unsupported disparity encoding {msg.image.encoding!r}")
    if msg.image.width <= 0 or msg.image.height <= 0:
        raise ValueError("disparity image dimensions must be positive")
    if msg.image.step < msg.image.width * 4:
        raise ValueError("disparity image step is smaller than width * sizeof(float32)")
    if msg.f <= 0.0 or msg.t <= 0.0:
        raise ValueError("disparity focal length and baseline must be positive")
    if max_depth_m <= 0.0:
        raise ValueError("max_depth_m must be positive")

    raw = np.frombuffer(msg.image.data, dtype=np.float32)
    disparity = raw.reshape((int(msg.image.height), int(msg.image.step) // 4))[:, : int(msg.image.width)]
    depth = np.zeros((int(msg.image.height), int(msg.image.width)), dtype=np.float32)
    valid = np.isfinite(disparity) & (disparity > np.float32(0.0))
    depth[valid] = np.float32(msg.f * msg.t) / disparity[valid]
    depth[~np.isfinite(depth)] = np.float32(0.0)
    depth[depth > np.float32(max_depth_m)] = np.float32(0.0)

    out = Image()
    out.header = msg.header
    out.height = msg.image.height
    out.width = msg.image.width
    out.encoding = "32FC1"
    out.is_bigendian = 0
    out.step = int(out.width) * 4
    out.data = np.ascontiguousarray(depth).tobytes()
    return out


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DisparityBaselinePatchNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
