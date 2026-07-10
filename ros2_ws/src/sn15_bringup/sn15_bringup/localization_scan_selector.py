from __future__ import annotations

import json
from copy import deepcopy
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener


class LocalizationScanSelector(Node):
    def __init__(self) -> None:
        super().__init__("sn15_localization_scan_selector")
        self.declare_parameter("rplidar_stale_timeout_s", 0.75)
        self.declare_parameter("oak_stale_timeout_s", 0.75)
        self.declare_parameter("rplidar_recover_hold_s", 2.0)
        self.declare_parameter("oak_fallback_enabled", False)
        self.declare_parameter("rplidar_retry_enabled", True)
        self.declare_parameter("rplidar_retry_period_s", 2.0)
        self.declare_parameter("initialpose_on_rplidar_recovery", True)
        self.declare_parameter("initialpose_xy_covariance", 0.05)
        self.declare_parameter("initialpose_yaw_covariance", 0.10)
        self.declare_parameter("state_publish_period_s", 0.5)
        self.declare_parameter("restamp_selected_scan", False)

        self._last_rplidar_s: float | None = None
        self._last_oak_s: float | None = None
        self._last_rplidar_recover_start_s: float | None = None
        self._last_state_publish_s = 0.0
        self._last_retry_s = -999.0
        self._source = "none"

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._scan_pub = self.create_publisher(LaserScan, "selected_scan", qos_profile_sensor_data)
        self._initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._stop_motor_client = self.create_client(Empty, "/stop_motor")
        self._start_motor_client = self.create_client(Empty, "/start_motor")
        self.create_subscription(LaserScan, "rplidar_scan", self._on_rplidar, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "oak_scan", self._on_oak, qos_profile_sensor_data)
        self.create_timer(0.1, self._on_timer)
        self.get_logger().info("SN15 localization scan selector started")

    def _on_rplidar(self, msg: LaserScan) -> None:
        now_s = monotonic()
        was_stale = self._source in {"rplidar_stale_hold", "none", "oak_depth"}
        self._last_rplidar_s = now_s
        if self._source != "oak_depth" or self._rplidar_recovered(now_s):
            if was_stale and bool(self.get_parameter("initialpose_on_rplidar_recovery").value):
                self._publish_initialpose_from_map_base()
            self._source = "rplidar"
            self._publish_scan(msg)
        self._publish_state(now_s)

    def _on_oak(self, msg: LaserScan) -> None:
        now_s = monotonic()
        self._last_oak_s = now_s
        if self._rplidar_fresh(now_s):
            if self._source != "oak_depth" or self._rplidar_recovered(now_s):
                self._source = "rplidar"
            self._publish_state(now_s)
            return
        if not bool(self.get_parameter("oak_fallback_enabled").value):
            if self._source != "rplidar_stale_hold":
                self.get_logger().warn("RPLidar localization scan stale; holding AMCL scan output instead of using OAK depth")
            self._source = "rplidar_stale_hold"
            self._last_rplidar_recover_start_s = None
            self._publish_state(now_s)
            return
        if self._source != "oak_depth":
            self.get_logger().warn("RPLidar localization scan stale; falling back to OAK depth scan")
        self._source = "oak_depth"
        self._last_rplidar_recover_start_s = None
        self._publish_scan(msg)
        self._publish_state(now_s)

    def _on_timer(self) -> None:
        now_s = monotonic()
        if self._source == "rplidar" and not self._rplidar_fresh(now_s):
            if bool(self.get_parameter("oak_fallback_enabled").value) and self._oak_fresh(now_s):
                self.get_logger().warn("RPLidar localization scan stale; waiting for OAK depth scan fallback")
                self._source = "oak_depth"
            else:
                self.get_logger().warn("RPLidar localization scan stale; holding AMCL scan output and retrying RPLidar")
                self._source = "rplidar_stale_hold"
        elif self._source == "oak_depth" and not self._oak_fresh(now_s):
            self._source = "none"
        if self._source == "rplidar_stale_hold":
            self._retry_rplidar(now_s)
        self._publish_state(now_s)

    def _publish_scan(self, msg: LaserScan) -> None:
        if bool(self.get_parameter("restamp_selected_scan").value):
            msg = deepcopy(msg)
            msg.header.stamp = self.get_clock().now().to_msg()
        self._scan_pub.publish(msg)

    def _retry_rplidar(self, now_s: float) -> None:
        if not bool(self.get_parameter("rplidar_retry_enabled").value):
            return
        retry_period_s = float(self.get_parameter("rplidar_retry_period_s").value)
        if now_s - self._last_retry_s < retry_period_s:
            return
        self._last_retry_s = now_s
        self.get_logger().warn("retrying RPLidar scan stream with stop_motor/start_motor")
        self._call_empty_service(self._stop_motor_client, "/stop_motor")
        self._call_empty_service(self._start_motor_client, "/start_motor")

    def _call_empty_service(self, client, name: str) -> None:
        if not client.service_is_ready():
            self.get_logger().warn(f"{name} service is not ready for RPLidar retry")
            return
        client.call_async(Empty.Request())

    def _publish_initialpose_from_map_base(self) -> None:
        try:
            transform = self._tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException as exc:
            self.get_logger().warn(f"cannot reseed AMCL from map->base_link on RPLidar recovery: {exc}")
            return
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = transform.transform.translation.x
        msg.pose.pose.position.y = transform.transform.translation.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = transform.transform.rotation
        xy_cov = float(self.get_parameter("initialpose_xy_covariance").value)
        yaw_cov = float(self.get_parameter("initialpose_yaw_covariance").value)
        msg.pose.covariance[0] = xy_cov
        msg.pose.covariance[7] = xy_cov
        msg.pose.covariance[35] = yaw_cov
        self._initialpose_pub.publish(msg)
        self.get_logger().warn(
            "reseeded AMCL from current map->base_link before resuming RPLidar localization: "
            f"x={msg.pose.pose.position.x:.3f} y={msg.pose.pose.position.y:.3f}"
        )

    def _rplidar_fresh(self, now_s: float) -> bool:
        if self._last_rplidar_s is None:
            return False
        return now_s - self._last_rplidar_s <= float(self.get_parameter("rplidar_stale_timeout_s").value)

    def _oak_fresh(self, now_s: float) -> bool:
        if self._last_oak_s is None:
            return False
        return now_s - self._last_oak_s <= float(self.get_parameter("oak_stale_timeout_s").value)

    def _rplidar_recovered(self, now_s: float) -> bool:
        if not self._rplidar_fresh(now_s):
            self._last_rplidar_recover_start_s = None
            return False
        if self._last_rplidar_recover_start_s is None:
            self._last_rplidar_recover_start_s = now_s
            return False
        return now_s - self._last_rplidar_recover_start_s >= float(
            self.get_parameter("rplidar_recover_hold_s").value
        )

    def _publish_state(self, now_s: float) -> None:
        period_s = float(self.get_parameter("state_publish_period_s").value)
        if now_s - self._last_state_publish_s < period_s:
            return
        self._last_state_publish_s = now_s
        payload = {
            "source": self._source,
            "oak_fallback_enabled": bool(self.get_parameter("oak_fallback_enabled").value),
            "rplidar_fresh": self._rplidar_fresh(now_s),
            "oak_fresh": self._oak_fresh(now_s),
            "rplidar_age_s": None if self._last_rplidar_s is None else now_s - self._last_rplidar_s,
            "oak_age_s": None if self._last_oak_s is None else now_s - self._last_oak_s,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LocalizationScanSelector()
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
