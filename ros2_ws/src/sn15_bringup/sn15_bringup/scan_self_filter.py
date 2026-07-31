from __future__ import annotations

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from sn15_bringup.scan_self_filter_core import ScanSelfFilterConfig, filter_self_scan


class ScanSelfFilter(Node):
    def __init__(self) -> None:
        super().__init__("sn15_scan_self_filter")
        self.declare_parameter("sensor_x_m", 0.205)
        self.declare_parameter("sensor_y_m", 0.0)
        self.declare_parameter("sensor_yaw_rad", 3.19)
        self.declare_parameter("mask_front_m", 0.25)
        self.declare_parameter("mask_rear_m", 0.12)
        self.declare_parameter("mask_half_width_m", 0.48)
        self.declare_parameter("state_publish_every_n", 20)

        self._seen = 0
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._scan_pub = self.create_publisher(LaserScan, "scan_out", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan_in", self._on_scan, qos_profile_sensor_data)
        self.get_logger().info("SN15 RPLidar base-frame self filter started")

    def _config(self) -> ScanSelfFilterConfig:
        return ScanSelfFilterConfig(
            sensor_x_m=float(self.get_parameter("sensor_x_m").value),
            sensor_y_m=float(self.get_parameter("sensor_y_m").value),
            sensor_yaw_rad=float(self.get_parameter("sensor_yaw_rad").value),
            mask_front_m=float(self.get_parameter("mask_front_m").value),
            mask_rear_m=float(self.get_parameter("mask_rear_m").value),
            mask_half_width_m=float(self.get_parameter("mask_half_width_m").value),
        )

    def _on_scan(self, msg: LaserScan) -> None:
        ranges, stats = filter_self_scan(
            msg.ranges,
            angle_min_rad=float(msg.angle_min),
            angle_increment_rad=float(msg.angle_increment),
            config=self._config(),
        )

        scan = LaserScan()
        scan.header = msg.header
        scan.angle_min = msg.angle_min
        scan.angle_max = msg.angle_max
        scan.angle_increment = msg.angle_increment
        scan.time_increment = msg.time_increment
        scan.scan_time = msg.scan_time
        scan.range_min = msg.range_min
        scan.range_max = msg.range_max
        scan.ranges = ranges
        scan.intensities = list(msg.intensities)
        self._scan_pub.publish(scan)

        self._seen += 1
        every_n = max(1, int(self.get_parameter("state_publish_every_n").value))
        if self._seen % every_n == 0:
            state = (
                f"input={stats.input_count} finite_in={stats.finite_input_count} "
                f"masked={stats.masked_count} finite_out={stats.finite_output_count}"
            )
            self.get_logger().info("self-filtered scan " + state)
            self._state_pub.publish(String(data=state))


def main() -> None:
    rclpy.init()
    node = ScanSelfFilter()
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
