from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from math import atan2, cos, hypot, sin
from time import monotonic

from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class JumpGuardConfig:
    max_map_jump_m: float
    max_map_yaw_jump_rad: float
    max_odom_motion_for_jump_m: float
    max_odom_yaw_for_jump_rad: float
    startup_grace_s: float
    relocalization_grace_s: float
    action_cooldown_s: float


class AmclJumpGuard(Node):
    def __init__(self) -> None:
        super().__init__("sn15_amcl_jump_guard")
        self._declare_parameters()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._initialpose_sub = self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self._on_initialpose, 10)

        self._cancel_client = self.create_client(CancelGoal, str(self.get_parameter("cancel_service").value))
        self._stop_clients = {
            service: self.create_client(Trigger, service)
            for service in list(self.get_parameter("stop_services").value)
        }

        self._started_s = monotonic()
        self._last_map_pose: Pose2D | None = None
        self._last_odom_pose: Pose2D | None = None
        self._last_action_s = 0.0
        self._last_publish_s = 0.0
        self._delocalized = False
        self._reason = "startup"
        self._relocalization_grace_until_s = self._started_s + self.config.startup_grace_s
        self._latest_metrics: dict[str, float] = {}

        self._timer = self.create_timer(float(self.get_parameter("period_s").value), self._on_timer)
        self._publish_state(force=True)
        self.get_logger().info("SN15 AMCL jump guard started")

    @property
    def config(self) -> JumpGuardConfig:
        return JumpGuardConfig(
            max_map_jump_m=float(self.get_parameter("max_map_jump_m").value),
            max_map_yaw_jump_rad=float(self.get_parameter("max_map_yaw_jump_rad").value),
            max_odom_motion_for_jump_m=float(self.get_parameter("max_odom_motion_for_jump_m").value),
            max_odom_yaw_for_jump_rad=float(self.get_parameter("max_odom_yaw_for_jump_rad").value),
            startup_grace_s=float(self.get_parameter("startup_grace_s").value),
            relocalization_grace_s=float(self.get_parameter("relocalization_grace_s").value),
            action_cooldown_s=float(self.get_parameter("action_cooldown_s").value),
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("period_s", 0.10)
        self.declare_parameter("state_publish_period_s", 0.5)
        self.declare_parameter("max_map_jump_m", 0.55)
        self.declare_parameter("max_map_yaw_jump_rad", 0.55)
        self.declare_parameter("max_odom_motion_for_jump_m", 0.20)
        self.declare_parameter("max_odom_yaw_for_jump_rad", 0.25)
        self.declare_parameter("startup_grace_s", 5.0)
        self.declare_parameter("relocalization_grace_s", 3.0)
        self.declare_parameter("action_cooldown_s", 2.0)
        self.declare_parameter("cancel_service", "/navigate_to_pose/_action/cancel_goal")
        self.declare_parameter(
            "stop_services",
            [
                "/sn15_manual_teleop/stop",
                "/sn15_drive_bridge/lock_wheels",
            ],
        )

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        del msg
        self._delocalized = False
        self._reason = "initialpose received; monitoring after relocalization grace"
        self._last_map_pose = None
        self._last_odom_pose = None
        self._latest_metrics = {}
        self._relocalization_grace_until_s = monotonic() + self.config.relocalization_grace_s
        self._publish_state(force=True)

    def _on_timer(self) -> None:
        now_s = monotonic()
        try:
            map_pose = self._lookup_pose(
                str(self.get_parameter("map_frame").value),
                str(self.get_parameter("base_frame").value),
            )
            odom_pose = self._lookup_pose(
                str(self.get_parameter("odom_frame").value),
                str(self.get_parameter("base_frame").value),
            )
        except TransformException as exc:
            self._reason = f"waiting for TF: {exc}"
            self._publish_state(force=False)
            return

        if self._last_map_pose is None or self._last_odom_pose is None:
            self._last_map_pose = map_pose
            self._last_odom_pose = odom_pose
            self._reason = "monitoring"
            self._publish_state(force=False)
            return

        metrics = _jump_metrics(self._last_map_pose, map_pose, self._last_odom_pose, odom_pose)
        self._latest_metrics = metrics
        self._last_map_pose = map_pose
        self._last_odom_pose = odom_pose

        if now_s < self._relocalization_grace_until_s:
            self._reason = "monitoring in relocalization grace"
            self._publish_state(force=False)
            return

        map_jumped = (
            metrics["map_delta_m"] > self.config.max_map_jump_m
            or abs(metrics["map_delta_yaw_rad"]) > self.config.max_map_yaw_jump_rad
        )
        odom_still = (
            metrics["odom_delta_m"] < self.config.max_odom_motion_for_jump_m
            and abs(metrics["odom_delta_yaw_rad"]) < self.config.max_odom_yaw_for_jump_rad
        )
        if map_jumped and odom_still:
            self._mark_delocalized(metrics)
        elif not self._delocalized:
            self._reason = "monitoring"
        self._publish_state(force=self._delocalized)

    def _mark_delocalized(self, metrics: dict[str, float]) -> None:
        self._delocalized = True
        self._reason = (
            "AMCL/map pose jump rejected: "
            f"map_delta={metrics['map_delta_m']:.3f}m yaw={metrics['map_delta_yaw_rad']:.3f}rad, "
            f"odom_delta={metrics['odom_delta_m']:.3f}m yaw={metrics['odom_delta_yaw_rad']:.3f}rad"
        )
        now_s = monotonic()
        if now_s - self._last_action_s < self.config.action_cooldown_s:
            return
        self._last_action_s = now_s
        self.get_logger().error(self._reason)
        self._cancel_nav_goal()
        self._call_stop_services()

    def _cancel_nav_goal(self) -> None:
        if not self._cancel_client.service_is_ready():
            self.get_logger().warn("Nav2 cancel service is unavailable during AMCL jump guard trigger")
            return
        request = CancelGoal.Request()
        request.goal_info = GoalInfo()
        self._cancel_client.call_async(request)

    def _call_stop_services(self) -> None:
        for service, client in self._stop_clients.items():
            if not client.service_is_ready():
                self.get_logger().warn(f"stop service unavailable during AMCL jump guard trigger: {service}")
                continue
            client.call_async(Trigger.Request())

    def _lookup_pose(self, parent_frame: str, child_frame: str) -> Pose2D:
        transform = self._tf_buffer.lookup_transform(parent_frame, child_frame, Time())
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return Pose2D(
            x=float(translation.x),
            y=float(translation.y),
            yaw=_yaw_from_quaternion(float(rotation.z), float(rotation.w)),
        )

    def _publish_state(self, *, force: bool) -> None:
        now_s = monotonic()
        period_s = float(self.get_parameter("state_publish_period_s").value)
        if not force and now_s - self._last_publish_s < period_s:
            return
        self._last_publish_s = now_s
        payload = {
            "ready": not self._delocalized,
            "delocalized": self._delocalized,
            "reason": self._reason,
            "metrics": self._latest_metrics,
            "config": asdict(self.config),
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def _jump_metrics(previous_map: Pose2D, current_map: Pose2D, previous_odom: Pose2D, current_odom: Pose2D) -> dict[str, float]:
    return {
        "map_delta_m": hypot(current_map.x - previous_map.x, current_map.y - previous_map.y),
        "map_delta_yaw_rad": _angle_delta(current_map.yaw, previous_map.yaw),
        "odom_delta_m": hypot(current_odom.x - previous_odom.x, current_odom.y - previous_odom.y),
        "odom_delta_yaw_rad": _angle_delta(current_odom.yaw, previous_odom.yaw),
    }


def _yaw_from_quaternion(z: float, w: float) -> float:
    return atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def _angle_delta(current: float, previous: float) -> float:
    return atan2(sin(current - previous), cos(current - previous))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AmclJumpGuard()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
