from __future__ import annotations

import json
from time import monotonic

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String

from sn15_bringup.mapping_sweep_core import SweepConfig, SweepState, front_clearance_m, update_forward_sweep


CONFIRM_TOKEN = "SN15_MAPPING_SWEEP"


class MappingSweepNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_mapping_sweep")
        self.declare_parameter("enabled", False)
        self.declare_parameter("confirm", "")
        self.declare_parameter("leg_distance_m", 0.5)
        self.declare_parameter("linear_mps", 0.05)
        self.declare_parameter("min_front_clearance_m", 0.70)
        self.declare_parameter("front_half_angle_rad", 0.35)
        self.declare_parameter("max_duration_s", 20.0)
        self.declare_parameter("max_odom_age_s", 0.5)
        self.declare_parameter("max_scan_age_s", 0.5)
        self.declare_parameter("max_imu_age_s", 0.5)
        self.declare_parameter("period_s", 0.05)
        self.enabled = bool(self.get_parameter("enabled").value)
        self.confirm = str(self.get_parameter("confirm").value)
        if self.enabled and self.confirm != CONFIRM_TOKEN:
            raise ValueError(f"enabled mapping sweep requires confirm={CONFIRM_TOKEN}")
        self.config = SweepConfig(
            leg_distance_m=float(self.get_parameter("leg_distance_m").value),
            linear_mps=float(self.get_parameter("linear_mps").value),
            min_front_clearance_m=float(self.get_parameter("min_front_clearance_m").value),
            front_half_angle_rad=float(self.get_parameter("front_half_angle_rad").value),
            max_duration_s=float(self.get_parameter("max_duration_s").value),
        )
        self.config.validate()
        self.state = SweepState()
        self._started_s = monotonic()
        self._odom: Odometry | None = None
        self._odom_s = 0.0
        self._scan: LaserScan | None = None
        self._scan_s = 0.0
        self._imu: Imu | None = None
        self._imu_s = 0.0
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(Odometry, "/visual_slam/tracking/odometry", self._on_odom, 10)
        self.create_subscription(LaserScan, "/oak/rgbd/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "/oak/imu/data", self._on_imu, qos_profile_sensor_data)
        self.create_timer(float(self.get_parameter("period_s").value), self._tick)
        self.get_logger().info(f"SN15 mapping sweep started enabled={self.enabled}")

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg
        self._odom_s = monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg
        self._scan_s = monotonic()

    def _on_imu(self, msg: Imu) -> None:
        self._imu = msg
        self._imu_s = monotonic()

    def _tick(self) -> None:
        if not self.enabled:
            self._publish_state("disabled", 0.0, None)
            return
        now_s = monotonic()
        if self._odom is None or now_s - self._odom_s > float(self.get_parameter("max_odom_age_s").value):
            self._publish_zero("waiting_for_fresh_odom")
            return
        if self._scan is None or now_s - self._scan_s > float(self.get_parameter("max_scan_age_s").value):
            self._publish_zero("waiting_for_fresh_scan")
            return
        if self._imu is None or now_s - self._imu_s > float(self.get_parameter("max_imu_age_s").value):
            self._publish_zero("waiting_for_fresh_imu")
            return
        pose = self._odom.pose.pose.position
        scan = self._scan
        clearance = front_clearance_m(
            list(scan.ranges),
            angle_min=float(scan.angle_min),
            angle_increment=float(scan.angle_increment),
            range_min=float(scan.range_min),
            range_max=float(scan.range_max),
            front_half_angle_rad=self.config.front_half_angle_rad,
        )
        self.state, linear_mps, reason = update_forward_sweep(
            self.state,
            x_m=float(pose.x),
            y_m=float(pose.y),
            clearance_m=clearance,
            elapsed_s=now_s - self._started_s,
            config=self.config,
        )
        twist = Twist()
        twist.linear.x = linear_mps
        self.cmd_pub.publish(twist)
        self._publish_state(reason, linear_mps, clearance)
        if self.state.finished or self.state.blocked or self.state.fault:
            self.enabled = False

    def _publish_zero(self, reason: str) -> None:
        self.cmd_pub.publish(Twist())
        self._publish_state(reason, 0.0, None)

    def _publish_state(self, reason: str, linear_mps: float, clearance_m: float | None) -> None:
        self.state_pub.publish(
            String(
                data=json.dumps(
                    {
                        "reason": reason,
                        "linear_mps": linear_mps,
                        "front_clearance_m": clearance_m,
                        "state": self.state.__dict__,
                    },
                    sort_keys=True,
                )
            )
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MappingSweepNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
