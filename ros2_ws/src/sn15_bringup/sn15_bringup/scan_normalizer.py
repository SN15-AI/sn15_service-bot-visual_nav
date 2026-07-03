from __future__ import annotations

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from sn15_bringup.scan_normalizer_core import ScanInput, ScanNormalizerConfig, normalize_scan


class ScanNormalizer(Node):
    def __init__(self) -> None:
        super().__init__("sn15_scan_normalizer")
        self.declare_parameter("target_count", 1102)
        self.declare_parameter("angle_min_rad", -3.141592653589793)
        self.declare_parameter("angle_max_rad", 3.141592653589793)
        self.declare_parameter("range_min_m", 0.15)
        self.declare_parameter("range_max_m", 16.0)
        self.declare_parameter("output_frame", "")
        self.declare_parameter("state_publish_every_n", 30)

        self._seen = 0
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._scan_pub = self.create_publisher(LaserScan, "scan_out", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan_in", self._on_scan, qos_profile_sensor_data)
        self.get_logger().info("SN15 fixed-count scan normalizer started")

    def _on_scan(self, msg: LaserScan) -> None:
        config = ScanNormalizerConfig(
            target_count=int(self.get_parameter("target_count").value),
            angle_min_rad=float(self.get_parameter("angle_min_rad").value),
            angle_max_rad=float(self.get_parameter("angle_max_rad").value),
            range_min_m=float(self.get_parameter("range_min_m").value),
            range_max_m=float(self.get_parameter("range_max_m").value),
        )
        ranges, stats = normalize_scan(
            config,
            ScanInput(
                ranges=tuple(float(value) for value in msg.ranges),
                angle_min_rad=float(msg.angle_min),
                angle_increment_rad=float(msg.angle_increment),
                range_min_m=float(msg.range_min),
                range_max_m=float(msg.range_max),
            ),
        )

        scan = LaserScan()
        scan.header = msg.header
        output_frame = str(self.get_parameter("output_frame").value)
        if output_frame:
            scan.header.frame_id = output_frame
        scan.angle_min = config.angle_min_rad
        scan.angle_max = config.angle_max_rad
        scan.angle_increment = config.angle_increment_rad
        scan.time_increment = 0.0
        scan.scan_time = float(msg.scan_time)
        scan.range_min = config.range_min_m
        scan.range_max = config.range_max_m
        scan.ranges = list(ranges)
        scan.intensities = []
        self._scan_pub.publish(scan)

        self._seen += 1
        every_n = max(1, int(self.get_parameter("state_publish_every_n").value))
        if self._seen % every_n == 0:
            state = (
                f"input_count={stats.input_count} target_count={config.target_count} "
                f"finite_input={stats.finite_input_count} finite_output={stats.finite_output_count}"
            )
            self.get_logger().info("normalized scan " + state)
            self._state_pub.publish(String(data=state))


def main() -> None:
    rclpy.init()
    node = ScanNormalizer()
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
