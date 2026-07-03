from __future__ import annotations

from time import monotonic

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from sn15_bringup.scan_merger_core import ScanMergerConfig, ScanSpec, merge_scans


class ScanMerger(Node):
    def __init__(self) -> None:
        super().__init__("sn15_scan_merger")
        self.declare_parameter("output_frame", "base_link")
        self.declare_parameter("angle_min_rad", -3.141592653589793)
        self.declare_parameter("angle_max_rad", 3.141592653589793)
        self.declare_parameter("angle_increment_rad", 0.01)
        self.declare_parameter("range_min_m", 0.12)
        self.declare_parameter("range_max_m", 6.0)
        self.declare_parameter("use_depth_scan", True)
        self.declare_parameter("max_source_age_delta_s", 0.10)
        self.declare_parameter("rplidar_x_m", 0.34)
        self.declare_parameter("rplidar_y_m", 0.0)
        self.declare_parameter("rplidar_yaw_rad", 3.19)
        self.declare_parameter("stale_timeout_s", 0.70)
        self.declare_parameter("publish_period_s", 0.10)
        self.declare_parameter("state_publish_period_s", 2.0)

        self._rplidar: LaserScan | None = None
        self._depth: LaserScan | None = None
        self._rplidar_s = 0.0
        self._depth_s = 0.0
        self._last_state_s = 0.0
        self._scan_pub = self.create_publisher(LaserScan, "fused_scan", qos_profile_sensor_data)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(LaserScan, "rplidar_scan", self._on_rplidar, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "depth_scan", self._on_depth, qos_profile_sensor_data)
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info("SN15 RPLidar/OAK mapping scan merger started")

    def _on_rplidar(self, msg: LaserScan) -> None:
        self._rplidar = msg
        self._rplidar_s = monotonic()

    def _on_depth(self, msg: LaserScan) -> None:
        self._depth = msg
        self._depth_s = monotonic()

    def _publish(self) -> None:
        now_s = monotonic()
        stale_timeout_s = float(self.get_parameter("stale_timeout_s").value)
        rplidar = self._scan_spec(self._rplidar) if self._rplidar and now_s - self._rplidar_s <= stale_timeout_s else None
        use_depth_scan = bool(self.get_parameter("use_depth_scan").value)
        depth = (
            self._scan_spec(self._depth)
            if use_depth_scan and self._depth and now_s - self._depth_s <= stale_timeout_s
            else None
        )
        if rplidar is not None and depth is not None:
            max_source_age_delta_s = float(self.get_parameter("max_source_age_delta_s").value)
            if max_source_age_delta_s > 0.0 and abs(self._rplidar_s - self._depth_s) > max_source_age_delta_s:
                depth = None
        if rplidar is None and depth is None:
            return

        config = ScanMergerConfig(
            angle_min_rad=float(self.get_parameter("angle_min_rad").value),
            angle_max_rad=float(self.get_parameter("angle_max_rad").value),
            angle_increment_rad=float(self.get_parameter("angle_increment_rad").value),
            range_min_m=float(self.get_parameter("range_min_m").value),
            range_max_m=float(self.get_parameter("range_max_m").value),
            rplidar_x_m=float(self.get_parameter("rplidar_x_m").value),
            rplidar_y_m=float(self.get_parameter("rplidar_y_m").value),
            rplidar_yaw_rad=float(self.get_parameter("rplidar_yaw_rad").value),
        )
        ranges, stats = merge_scans(config=config, rplidar=rplidar, depth=depth)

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
            sources = []
            if rplidar is not None:
                sources.append("rplidar")
            if depth is not None:
                sources.append("depth")
            rplidar_age_s = now_s - self._rplidar_s if self._rplidar else None
            depth_age_s = now_s - self._depth_s if self._depth else None
            rplidar_age_text = f"{rplidar_age_s:.2f}" if rplidar_age_s is not None else "n/a"
            depth_age_text = f"{depth_age_s:.2f}" if depth_age_s is not None else "n/a"
            self.get_logger().info(
                "fused mapping scan "
                f"sources={','.join(sources)} "
                f"projected={stats.projected} finite_bins={stats.finite_bins} "
                f"rplidar_age_s={rplidar_age_text} "
                f"depth_age_s={depth_age_text}"
            )
            self._state_pub.publish(String(data=",".join(sources)))

    @staticmethod
    def _scan_spec(msg: LaserScan) -> ScanSpec:
        return ScanSpec(
            ranges=tuple(float(value) for value in msg.ranges),
            angle_min_rad=float(msg.angle_min),
            angle_increment_rad=float(msg.angle_increment),
            range_min_m=float(msg.range_min),
            range_max_m=float(msg.range_max),
        )


def main() -> None:
    rclpy.init()
    node = ScanMerger()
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
