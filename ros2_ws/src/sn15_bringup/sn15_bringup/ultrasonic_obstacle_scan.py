from __future__ import annotations

import json
from time import monotonic

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String

from sn15_bringup.ultrasonic_obstacle_scan_core import (
    DEFAULT_ULTRASONIC_SENSOR_POSES,
    UltrasonicObstacleReading,
    UltrasonicObstacleScanConfig,
    ultrasonic_obstacle_scan_ranges,
)


class UltrasonicObstacleScan(Node):
    def __init__(self) -> None:
        super().__init__("sn15_ultrasonic_obstacle_scan")
        self.declare_parameter("output_frame", "base_link")
        self.declare_parameter("topic_prefix", "/sn15/ultrasonic")
        self.declare_parameter(
            "sensor_names",
            ["front_left", "front_center", "front_right", "left", "back_left", "middle_back", "back_right", "right"],
        )
        self.declare_parameter("angle_min_rad", -3.141592653589793)
        self.declare_parameter("angle_max_rad", 3.141592653589793)
        self.declare_parameter("angle_increment_rad", 0.02)
        self.declare_parameter("range_min_m", 0.03)
        self.declare_parameter("range_max_m", 2.05)
        self.declare_parameter("stale_timeout_s", 0.45)
        self.declare_parameter("front_mark_distance_m", 2.00)
        self.declare_parameter("rear_mark_distance_m", 2.00)
        self.declare_parameter("side_mark_distance_m", 2.00)
        self.declare_parameter("clear_range_m", 2.05)
        self.declare_parameter("project_clear_readings", False)
        self.declare_parameter("mark_half_width_rad", 0.08)
        self.declare_parameter("publish_period_s", 0.10)
        self.declare_parameter("state_publish_period_s", 1.0)

        self._readings: dict[str, tuple[Range, float]] = {}
        self._last_state_s = 0.0
        self._sensor_names = tuple(str(name) for name in self.get_parameter("sensor_names").value)
        topic_prefix = str(self.get_parameter("topic_prefix").value).rstrip("/")
        self._scan_pub = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        for sensor_name in self._sensor_names:
            self.create_subscription(
                Range,
                f"{topic_prefix}/{sensor_name}",
                lambda msg, name=sensor_name: self._on_range(name, msg),
                qos_profile_sensor_data,
            )
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info("SN15 ultrasonic obstacle scan projector started")

    def _on_range(self, name: str, msg: Range) -> None:
        self._readings[name] = (msg, monotonic())

    def _publish(self) -> None:
        now_s = monotonic()
        config = UltrasonicObstacleScanConfig(
            angle_min_rad=float(self.get_parameter("angle_min_rad").value),
            angle_max_rad=float(self.get_parameter("angle_max_rad").value),
            angle_increment_rad=float(self.get_parameter("angle_increment_rad").value),
            range_min_m=float(self.get_parameter("range_min_m").value),
            range_max_m=float(self.get_parameter("range_max_m").value),
            stale_timeout_s=float(self.get_parameter("stale_timeout_s").value),
            front_mark_distance_m=float(self.get_parameter("front_mark_distance_m").value),
            rear_mark_distance_m=float(self.get_parameter("rear_mark_distance_m").value),
            side_mark_distance_m=float(self.get_parameter("side_mark_distance_m").value),
            clear_range_m=float(self.get_parameter("clear_range_m").value),
            project_clear_readings=bool(self.get_parameter("project_clear_readings").value),
            mark_half_width_rad=float(self.get_parameter("mark_half_width_rad").value),
        )
        readings = []
        for name in self._sensor_names:
            sample = self._readings.get(name)
            if sample is None:
                readings.append(UltrasonicObstacleReading(name, float("inf"), config.range_min_m, config.range_max_m, config.stale_timeout_s + 1.0))
                continue
            msg, stamp_s = sample
            readings.append(
                UltrasonicObstacleReading(
                    name,
                    float(msg.range),
                    float(msg.min_range),
                    float(msg.max_range),
                    now_s - stamp_s,
                )
            )
        ranges, stats = ultrasonic_obstacle_scan_ranges(
            tuple(readings),
            sensor_poses=DEFAULT_ULTRASONIC_SENSOR_POSES,
            config=config,
        )

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = str(self.get_parameter("output_frame").value)
        scan.angle_min = config.angle_min_rad
        scan.angle_max = config.angle_max_rad
        scan.angle_increment = config.angle_increment_rad
        scan.time_increment = 0.0
        scan.scan_time = float(self.get_parameter("publish_period_s").value)
        scan.range_min = config.range_min_m
        scan.range_max = config.range_max_m
        scan.ranges = list(ranges)
        self._scan_pub.publish(scan)

        state_period_s = float(self.get_parameter("state_publish_period_s").value)
        if now_s - self._last_state_s >= state_period_s:
            self._last_state_s = now_s
            self._state_pub.publish(
                String(
                    data=json.dumps(
                        {
                            "fresh": stats.fresh,
                            "stale": stats.stale,
                            "marked": stats.marked,
                            "clearing": stats.clearing,
                            "finite_bins": stats.finite_bins,
                            "marked_sensors": list(stats.marked_sensors),
                            "project_clear_readings": config.project_clear_readings,
                        },
                        sort_keys=True,
                    )
                )
            )


def main() -> None:
    rclpy.init()
    node = UltrasonicObstacleScan()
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
