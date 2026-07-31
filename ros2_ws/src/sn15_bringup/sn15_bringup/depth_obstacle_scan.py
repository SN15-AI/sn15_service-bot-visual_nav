from __future__ import annotations

import json
from time import monotonic

import numpy as np

import rclpy
from dataclasses import fields
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String

from sn15_bringup.depth_obstacle_scan_core import (
    CameraIntrinsics,
    DepthObstacleScanConfig,
    blocked_stop_scan_ranges,
    depth_to_obstacle_scan,
)


class DepthObstacleScanNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_depth_obstacle_scan")
        self._declare_parameters()
        self.config = self._read_config()
        self.config.validate()
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._intrinsics: CameraIntrinsics | None = None
        self._scan_pub = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._info_sub = self.create_subscription(CameraInfo, "depth_camera_info", self._on_camera_info, qos_profile_sensor_data)
        self._depth_sub = self.create_subscription(Image, "depth", self._on_depth, qos_profile_sensor_data)
        self._frames = 0
        self._last_scan_publish_s = 0.0
        self._last_watchdog_warn_s = 0.0
        self._last_state_publish_s = 0.0
        self._watchdog_timer = self.create_timer(
            float(self.get_parameter("watchdog_publish_period_s").value),
            self._on_watchdog_timer,
        )
        self.get_logger().info("SN15 height-filtered depth obstacle scan started")

    def _on_set_parameters(self, parameters):
        config_names = {field.name for field in fields(DepthObstacleScanConfig)}
        updates = {}
        for parameter in parameters:
            if parameter.name in config_names:
                current = getattr(self.config, parameter.name)
                try:
                    updates[parameter.name] = int(parameter.value) if isinstance(current, int) else float(parameter.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason=f"{parameter.name} must be numeric")
        if not updates:
            return SetParametersResult(successful=True)

        values = {field.name: getattr(self.config, field.name) for field in fields(DepthObstacleScanConfig)}
        values.update(updates)
        try:
            next_config = DepthObstacleScanConfig(**values)
            next_config.validate()
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        self.config = next_config
        return SetParametersResult(successful=True)

    def _declare_parameters(self) -> None:
        self.declare_parameter("output_frame", "base_link")
        self.declare_parameter("scan_time", 0.0667)
        self.declare_parameter("camera_x_m", 0.26)
        self.declare_parameter("camera_y_m", 0.0)
        self.declare_parameter("camera_z_m", 0.62)
        self.declare_parameter("min_obstacle_height_m", 0.08)
        self.declare_parameter("max_obstacle_height_m", 1.20)
        self.declare_parameter("range_min_m", 0.12)
        self.declare_parameter("range_max_m", 2.50)
        self.declare_parameter("angle_min_rad", -0.95)
        self.declare_parameter("angle_max_rad", 0.95)
        self.declare_parameter("angle_increment_rad", 0.01)
        self.declare_parameter("row_stride", 3)
        self.declare_parameter("col_stride", 2)
        self.declare_parameter("row_min_ratio", 0.0)
        self.declare_parameter("row_max_ratio", 1.0)
        self.declare_parameter("min_points_per_bin", 2)
        self.declare_parameter("self_mask_front_m", 0.36)
        self.declare_parameter("self_mask_rear_m", 0.34)
        self.declare_parameter("self_mask_half_width_m", 0.24)
        self.declare_parameter("stamp_scans_with_current_time", True)
        self.declare_parameter("stale_depth_stop_timeout_s", 0.75)
        self.declare_parameter("watchdog_publish_period_s", 0.20)
        self.declare_parameter("state_publish_period_s", 0.25)
        self.declare_parameter("min_valid_depth_points", 512)
        self.declare_parameter("max_obstacle_points", 0)
        self.declare_parameter("max_finite_bins_for_spike", 0)

    def _read_config(self) -> DepthObstacleScanConfig:
        return DepthObstacleScanConfig(
            camera_x_m=float(self.get_parameter("camera_x_m").value),
            camera_y_m=float(self.get_parameter("camera_y_m").value),
            camera_z_m=float(self.get_parameter("camera_z_m").value),
            min_obstacle_height_m=float(self.get_parameter("min_obstacle_height_m").value),
            max_obstacle_height_m=float(self.get_parameter("max_obstacle_height_m").value),
            range_min_m=float(self.get_parameter("range_min_m").value),
            range_max_m=float(self.get_parameter("range_max_m").value),
            angle_min_rad=float(self.get_parameter("angle_min_rad").value),
            angle_max_rad=float(self.get_parameter("angle_max_rad").value),
            angle_increment_rad=float(self.get_parameter("angle_increment_rad").value),
            row_stride=int(self.get_parameter("row_stride").value),
            col_stride=int(self.get_parameter("col_stride").value),
            row_min_ratio=float(self.get_parameter("row_min_ratio").value),
            row_max_ratio=float(self.get_parameter("row_max_ratio").value),
            min_points_per_bin=int(self.get_parameter("min_points_per_bin").value),
            self_mask_front_m=float(self.get_parameter("self_mask_front_m").value),
            self_mask_rear_m=float(self.get_parameter("self_mask_rear_m").value),
            self_mask_half_width_m=float(self.get_parameter("self_mask_half_width_m").value),
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._intrinsics = CameraIntrinsics(
            fx=float(msg.k[0]),
            fy=float(msg.k[4]),
            cx=float(msg.k[2]),
            cy=float(msg.k[5]),
        )

    def _on_depth(self, msg: Image) -> None:
        if self._intrinsics is None:
            return
        try:
            depth_m = _depth_image_to_meters(msg)
            result = depth_to_obstacle_scan(depth_m, self._intrinsics, self.config)
        except Exception as exc:
            self.get_logger().error(f"failed to convert depth image to obstacle scan: {exc}")
            return

        scan = LaserScan()
        scan.header.stamp = self._scan_stamp(msg)
        scan.header.frame_id = str(self.get_parameter("output_frame").value)
        scan.angle_min = self.config.angle_min_rad
        scan.angle_max = self.config.angle_max_rad
        scan.angle_increment = self.config.angle_increment_rad
        scan.time_increment = 0.0
        scan.scan_time = float(self.get_parameter("scan_time").value)
        scan.range_min = self.config.range_min_m
        scan.range_max = self.config.range_max_m
        max_obstacle_points = int(self.get_parameter("max_obstacle_points").value)
        max_finite_bins_for_spike = int(self.get_parameter("max_finite_bins_for_spike").value)
        finite_bins = sum(1 for value in result.ranges if np.isfinite(value))
        suppressed_obstacle_spike = (
            max_obstacle_points > 0
            and max_finite_bins_for_spike > 0
            and result.obstacle_points > max_obstacle_points
            and finite_bins > max_finite_bins_for_spike
        )
        scan.ranges = [float("inf") for _ in result.ranges] if suppressed_obstacle_spike else list(result.ranges)
        self._scan_pub.publish(scan)
        self._last_scan_publish_s = monotonic()
        self._publish_state(
            {
                "status": "suppressed_obstacle_spike" if suppressed_obstacle_spike else "real_depth",
                "ready": result.valid_depth_points >= int(self.get_parameter("min_valid_depth_points").value),
                "sampled_points": result.sampled_points,
                "valid_depth_points": result.valid_depth_points,
                "projected_points": result.projected_points,
                "obstacle_points": result.obstacle_points,
                "finite_bins": finite_bins,
                "published_obstacle_points": 0 if suppressed_obstacle_spike else result.obstacle_points,
                "max_obstacle_points": max_obstacle_points,
                "max_finite_bins_for_spike": max_finite_bins_for_spike,
                "floor_rejected_points": result.floor_rejected_points,
                "self_rejected_points": result.self_rejected_points,
                "min_valid_depth_points": int(self.get_parameter("min_valid_depth_points").value),
            },
            force=False,
        )

        self._frames += 1
        if self._frames % 150 == 0:
            self.get_logger().info(
                "depth obstacle scan stats: "
                f"projected={result.projected_points} obstacles={result.obstacle_points} "
                f"finite_bins={finite_bins} "
                f"height_rejected={result.floor_rejected_points} self_rejected={result.self_rejected_points} "
                f"suppressed={suppressed_obstacle_spike}"
            )

    def _on_watchdog_timer(self) -> None:
        now_s = monotonic()
        stale_timeout_s = float(self.get_parameter("stale_depth_stop_timeout_s").value)
        if stale_timeout_s <= 0.0:
            return
        if self._last_scan_publish_s > 0.0 and now_s - self._last_scan_publish_s <= stale_timeout_s:
            return

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = str(self.get_parameter("output_frame").value)
        scan.angle_min = self.config.angle_min_rad
        scan.angle_max = self.config.angle_max_rad
        scan.angle_increment = self.config.angle_increment_rad
        scan.time_increment = 0.0
        scan.scan_time = float(self.get_parameter("scan_time").value)
        scan.range_min = self.config.range_min_m
        scan.range_max = self.config.range_max_m
        scan.ranges = list(blocked_stop_scan_ranges(self.config))
        self._scan_pub.publish(scan)
        reason = "waiting for first valid depth frame" if self._last_scan_publish_s <= 0.0 else f"depth scan stale for {now_s - self._last_scan_publish_s:.3f}s"
        self._publish_state(
            {
                "status": "fail_closed_stop_scan",
                "ready": False,
                "reason": reason,
                "sampled_points": 0,
                "valid_depth_points": 0,
                "projected_points": 0,
                "obstacle_points": len(scan.ranges),
                "min_valid_depth_points": int(self.get_parameter("min_valid_depth_points").value),
            },
            force=False,
        )

        if now_s - self._last_watchdog_warn_s >= 2.0:
            self._last_watchdog_warn_s = now_s
            self.get_logger().warn(f"publishing fail-closed stop scan: {reason}")

    def _scan_stamp(self, msg: Image):
        if bool(self.get_parameter("stamp_scans_with_current_time").value):
            return self.get_clock().now().to_msg()
        return msg.header.stamp

    def _publish_state(self, payload: dict[str, object], *, force: bool) -> None:
        now_s = monotonic()
        if not force and now_s - self._last_state_publish_s < float(self.get_parameter("state_publish_period_s").value):
            return
        self._last_state_publish_s = now_s
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def _depth_image_to_meters(msg: Image) -> np.ndarray:
    if msg.encoding in ("16UC1", "mono16"):
        raw = np.frombuffer(msg.data, dtype=np.uint16)
        values = raw.reshape((int(msg.height), int(msg.step) // 2))[:, : int(msg.width)]
        return values.astype(np.float32) * np.float32(0.001)
    if msg.encoding == "32FC1":
        raw = np.frombuffer(msg.data, dtype=np.float32)
        return raw.reshape((int(msg.height), int(msg.step) // 4))[:, : int(msg.width)]
    raise ValueError(f"unsupported depth image encoding: {msg.encoding}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DepthObstacleScanNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
