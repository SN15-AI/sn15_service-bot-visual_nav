from __future__ import annotations

from dataclasses import asdict
import json
from time import monotonic

from nav2_msgs.msg import Costmap as Nav2Costmap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String

from sn15_bringup.navigation_supervisor_core import (
    NavigationSupervisorConfig,
    NavigationSupervisorInputs,
    NavigationSupervisorState,
)


class NavigationSupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_navigation_supervisor")
        self._declare_parameters()
        self.config = self._read_config()
        self.state = NavigationSupervisorState(self.config)
        self._last_vslam_health_s: float | None = None
        self._vslam_ready = False
        self._vslam_reason = "no VSLAM health received"
        self._last_perception_s: float | None = None
        self._last_costmap_s: float | None = None
        self._last_publish_s = 0.0
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._estop_pub = self.create_publisher(Bool, "/sn15_safety_gate/estop_cmd", 10)
        self._health_sub = self.create_subscription(String, "/sn15_vslam_gate/health", self._on_vslam_health, state_qos)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        perception_topic = str(self.get_parameter("perception_topic").value)
        perception_type = str(self.get_parameter("perception_type").value)
        if perception_type == "scan":
            self._pointcloud_sub = self.create_subscription(LaserScan, perception_topic, self._on_pointcloud, sensor_qos)
        else:
            self._pointcloud_sub = self.create_subscription(PointCloud2, perception_topic, self._on_pointcloud, sensor_qos)
        costmap_volatile_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        costmap_transient_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._costmap_sub = self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, costmap_volatile_qos)
        self._costmap_transient_sub = self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, costmap_transient_qos)
        self._costmap_raw_sub = self.create_subscription(Nav2Costmap, "/global_costmap/costmap_raw", self._on_nav2_costmap, costmap_transient_qos)
        self._timer = self.create_timer(float(self.get_parameter("period_s").value), self._on_timer)
        self._publish_state(force=True)
        self.get_logger().info("SN15 navigation supervisor started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("vslam_health_timeout_s", 1.0)
        self.declare_parameter("perception_timeout_s", 0.75)
        self.declare_parameter("pointcloud_topic", "/oak/rgbd/points_nav")
        self.declare_parameter("perception_topic", "/oak/rgbd/scan")
        self.declare_parameter("perception_type", "scan")
        self.declare_parameter("costmap_timeout_s", 1.5)
        self.declare_parameter("require_costmap", True)
        self.declare_parameter("estop_on_unready_after_ready", True)
        self.declare_parameter("period_s", 0.2)
        self.declare_parameter("state_publish_period_s", 0.5)

    def _read_config(self) -> NavigationSupervisorConfig:
        return NavigationSupervisorConfig(
            vslam_health_timeout_s=float(self.get_parameter("vslam_health_timeout_s").value),
            perception_timeout_s=float(self.get_parameter("perception_timeout_s").value),
            costmap_timeout_s=float(self.get_parameter("costmap_timeout_s").value),
            require_costmap=bool(self.get_parameter("require_costmap").value),
            estop_on_unready_after_ready=bool(self.get_parameter("estop_on_unready_after_ready").value),
        )

    def _on_vslam_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._vslam_ready = False
            self._vslam_reason = "VSLAM gate health JSON is invalid"
            self._last_vslam_health_s = monotonic()
            return
        self._vslam_ready = bool(payload.get("ready", False))
        self._vslam_reason = str(payload.get("reason", ""))
        self._last_vslam_health_s = monotonic()

    def _on_pointcloud(self, msg: PointCloud2) -> None:
        del msg
        self._last_perception_s = monotonic()

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        del msg
        self._last_costmap_s = monotonic()

    def _on_nav2_costmap(self, msg: Nav2Costmap) -> None:
        del msg
        self._last_costmap_s = monotonic()

    def _on_timer(self) -> None:
        decision = self._publish_state(force=False)
        if decision.should_estop:
            self._estop_pub.publish(Bool(data=True))
            self.get_logger().error(f"navigation supervisor latched e-stop: {decision.reason}")

    def _publish_state(self, force: bool):
        now_s = monotonic()
        decision = self.state.evaluate(
            NavigationSupervisorInputs(
                now_s=now_s,
                vslam_health_wall_s=self._last_vslam_health_s,
                vslam_ready=self._vslam_ready,
                vslam_reason=self._vslam_reason,
                perception_wall_s=self._last_perception_s,
                costmap_wall_s=self._last_costmap_s,
            )
        )
        if force or now_s - self._last_publish_s >= float(self.get_parameter("state_publish_period_s").value) or decision.should_estop:
            self._last_publish_s = now_s
            payload = {
                "ready": decision.ready,
                "reason": decision.reason,
                "should_estop": decision.should_estop,
                "ever_ready": self.state.ever_ready,
                "ages": {
                    "vslam_health_s": decision.vslam_age_s,
                    "perception_s": decision.perception_age_s,
                    "costmap_s": decision.costmap_age_s,
                },
                "config": asdict(self.config),
            }
            self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        return decision


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = NavigationSupervisorNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
