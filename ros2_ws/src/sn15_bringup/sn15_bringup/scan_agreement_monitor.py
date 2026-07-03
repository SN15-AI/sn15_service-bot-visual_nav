from __future__ import annotations

import json
from math import atan2, cos, floor, isfinite, sin, sqrt
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class ScanAgreementMonitor(Node):
    def __init__(self) -> None:
        super().__init__("sn15_scan_agreement_monitor")
        self.declare_parameter("angle_min_rad", -0.95)
        self.declare_parameter("angle_max_rad", 0.95)
        self.declare_parameter("angle_increment_rad", 0.03)
        self.declare_parameter("range_min_m", 0.12)
        self.declare_parameter("range_max_m", 3.0)
        self.declare_parameter("agreement_tolerance_m", 0.35)
        self.declare_parameter("stale_timeout_s", 0.75)
        self.declare_parameter("publish_period_s", 1.0)
        self.declare_parameter("rplidar_x_m", 0.34)
        self.declare_parameter("rplidar_y_m", 0.0)
        self.declare_parameter("rplidar_yaw_rad", 3.52)

        self._rplidar: LaserScan | None = None
        self._depth: LaserScan | None = None
        self._rplidar_s = 0.0
        self._depth_s = 0.0

        self._state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(LaserScan, "rplidar_scan", self._on_rplidar, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "depth_scan", self._on_depth, qos_profile_sensor_data)
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info("SN15 lidar/depth scan agreement monitor started")

    def _on_rplidar(self, msg: LaserScan) -> None:
        self._rplidar = msg
        self._rplidar_s = monotonic()

    def _on_depth(self, msg: LaserScan) -> None:
        self._depth = msg
        self._depth_s = monotonic()

    def _publish(self) -> None:
        now_s = monotonic()
        stale_timeout_s = float(self.get_parameter("stale_timeout_s").value)
        rplidar_ready = self._rplidar is not None and now_s - self._rplidar_s <= stale_timeout_s
        depth_ready = self._depth is not None and now_s - self._depth_s <= stale_timeout_s

        payload: dict[str, object] = {
            "rplidar_ready": rplidar_ready,
            "depth_ready": depth_ready,
            "rplidar_age_s": None if self._rplidar is None else round(now_s - self._rplidar_s, 3),
            "depth_age_s": None if self._depth is None else round(now_s - self._depth_s, 3),
        }
        if not rplidar_ready or not depth_ready:
            payload["status"] = "waiting_for_both_sensors"
            self._publish_state(payload)
            return

        rplidar_bins = self._project_scan(
            self._rplidar,
            x_offset_m=float(self.get_parameter("rplidar_x_m").value),
            y_offset_m=float(self.get_parameter("rplidar_y_m").value),
            yaw_rad=float(self.get_parameter("rplidar_yaw_rad").value),
        )
        depth_bins = self._project_scan(self._depth, x_offset_m=0.0, y_offset_m=0.0, yaw_rad=0.0)
        tolerance_m = float(self.get_parameter("agreement_tolerance_m").value)

        both = 0
        agree = 0
        conflict = 0
        lidar_only = 0
        depth_only = 0
        for lidar_range, depth_range in zip(rplidar_bins, depth_bins):
            lidar_finite = isfinite(lidar_range)
            depth_finite = isfinite(depth_range)
            if lidar_finite and depth_finite:
                both += 1
                if abs(lidar_range - depth_range) <= tolerance_m:
                    agree += 1
                else:
                    conflict += 1
            elif lidar_finite:
                lidar_only += 1
            elif depth_finite:
                depth_only += 1

        lidar_bins = sum(1 for value in rplidar_bins if isfinite(value))
        depth_bins_count = sum(1 for value in depth_bins if isfinite(value))
        payload.update(
            {
                "status": "both_sensors_sampled",
                "agree_bins": agree,
                "both_bins": both,
                "conflict_bins": conflict,
                "lidar_only_bins": lidar_only,
                "depth_only_bins": depth_only,
                "lidar_bins": lidar_bins,
                "depth_bins": depth_bins_count,
                "agreement_ratio": round(agree / both, 3) if both else None,
            }
        )
        self.get_logger().info(
            "fusion scan agreement "
            f"agree={agree} both={both} conflict={conflict} "
            f"lidar_only={lidar_only} depth_only={depth_only} "
            f"lidar_bins={lidar_bins} depth_bins={depth_bins_count}"
        )
        self._publish_state(payload)

    def _project_scan(self, msg: LaserScan, *, x_offset_m: float, y_offset_m: float, yaw_rad: float) -> list[float]:
        angle_min = float(self.get_parameter("angle_min_rad").value)
        angle_max = float(self.get_parameter("angle_max_rad").value)
        angle_increment = float(self.get_parameter("angle_increment_rad").value)
        range_min = float(self.get_parameter("range_min_m").value)
        range_max = float(self.get_parameter("range_max_m").value)
        bin_count = int(floor((angle_max - angle_min) / angle_increment)) + 1
        bins = [float("inf")] * bin_count

        yaw_cos = cos(yaw_rad)
        yaw_sin = sin(yaw_rad)
        source_min = float(msg.range_min)
        source_max = float(msg.range_max)
        for index, raw_range in enumerate(msg.ranges):
            scan_range = float(raw_range)
            if not isfinite(scan_range):
                continue
            if scan_range < source_min or scan_range > source_max:
                continue
            source_angle = float(msg.angle_min) + float(index) * float(msg.angle_increment)
            source_x = scan_range * cos(source_angle)
            source_y = scan_range * sin(source_angle)
            base_x = x_offset_m + yaw_cos * source_x - yaw_sin * source_y
            base_y = y_offset_m + yaw_sin * source_x + yaw_cos * source_y
            base_range = sqrt(base_x * base_x + base_y * base_y)
            if base_range < range_min or base_range > range_max:
                continue
            base_angle = atan2(base_y, base_x)
            if base_angle < angle_min or base_angle > angle_max:
                continue
            bin_index = int(round((base_angle - angle_min) / angle_increment))
            if 0 <= bin_index < len(bins) and base_range < bins[bin_index]:
                bins[bin_index] = base_range
        return bins

    def _publish_state(self, payload: dict[str, object]) -> None:
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main() -> None:
    rclpy.init()
    node = ScanAgreementMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
