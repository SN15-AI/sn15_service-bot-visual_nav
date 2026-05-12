from __future__ import annotations

from dataclasses import asdict
import json
from time import monotonic

from geometry_msgs.msg import TransformStamped
from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from sn15_bringup.vslam_gate_core import VslamGateConfig, VslamGateState


class VslamOdometryGate(Node):
    def __init__(self) -> None:
        super().__init__("sn15_vslam_gate")
        self._declare_parameters()
        self.config = self._read_config()
        self.state = VslamGateState(self.config)
        self._last_payload: dict[str, object] = {}
        self._last_health_publish_s = 0.0
        self._odom_pub = self.create_publisher(Odometry, "odometry", 20)
        health_qos = QoSProfile(depth=1)
        health_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._health_pub = self.create_publisher(String, "health", health_qos)
        self._tf_broadcaster = TransformBroadcaster(self)
        sensor_qos = QoSProfile(depth=20)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self._odom_sub = self.create_subscription(Odometry, "raw_odometry", self._on_odometry, sensor_qos)
        self._status_sub = self.create_subscription(VisualSlamStatus, "status", self._on_status, sensor_qos)
        self._timer = self.create_timer(float(self.get_parameter("health_period_s").value), self._on_timer)
        self._publish_health(False, False, "waiting for visual_slam odometry", force=True)
        self.get_logger().info("SN15 VSLAM gate started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("max_odom_age_s", 0.50)
        self.declare_parameter("min_quaternion_norm", 0.90)
        self.declare_parameter("max_quaternion_norm", 1.10)
        self.declare_parameter("require_success_status", True)
        self.declare_parameter("required_consecutive_valid", 5)
        self.declare_parameter("max_valid_linear_speed_mps", 0.75)
        self.declare_parameter("max_valid_angular_speed_radps", 1.5)
        self.declare_parameter("max_valid_position_jump_m", 0.35)
        self.declare_parameter("reseed_after_invalid_s", 2.0)
        self.declare_parameter("health_period_s", 0.5)

    def _read_config(self) -> VslamGateConfig:
        return VslamGateConfig(
            odom_frame=str(self.get_parameter("odom_frame").value),
            base_frame=str(self.get_parameter("base_frame").value),
            max_odom_age_s=float(self.get_parameter("max_odom_age_s").value),
            min_quaternion_norm=float(self.get_parameter("min_quaternion_norm").value),
            max_quaternion_norm=float(self.get_parameter("max_quaternion_norm").value),
            require_success_status=bool(self.get_parameter("require_success_status").value),
            required_consecutive_valid=int(self.get_parameter("required_consecutive_valid").value),
            max_valid_linear_speed_mps=float(self.get_parameter("max_valid_linear_speed_mps").value),
            max_valid_angular_speed_radps=float(self.get_parameter("max_valid_angular_speed_radps").value),
            max_valid_position_jump_m=float(self.get_parameter("max_valid_position_jump_m").value),
            reseed_after_invalid_s=float(self.get_parameter("reseed_after_invalid_s").value),
        )

    def _on_status(self, msg: VisualSlamStatus) -> None:
        self.state.update_status(int(msg.vo_state))

    def _on_odometry(self, msg: Odometry) -> None:
        now_ros_s = self.get_clock().now().nanoseconds / 1_000_000_000.0
        decision = self.state.evaluate(msg, now_ros_s=now_ros_s)
        if not decision.valid:
            ready = self._last_trusted_odom_is_fresh()
            reason = decision.reason if not ready else f"holding last trusted odometry; rejected sample: {decision.reason}"
            self._publish_health(False, ready, reason, decision=decision, force=False)
            return
        self._odom_pub.publish(msg)
        self._tf_broadcaster.sendTransform(_odom_to_transform(msg))
        self._publish_health(True, decision.ready, decision.reason, decision=decision, force=False)

    def _on_timer(self) -> None:
        if self.state.last_valid_wall_s is None:
            self._publish_health(False, False, "no valid visual_slam odometry received", force=False)
            return
        age_s = monotonic() - self.state.last_valid_wall_s
        if age_s > self.config.max_odom_age_s:
            self.state.consecutive_valid = 0
            self._publish_health(False, False, f"valid visual_slam odometry timeout: {age_s:.3f}s", force=False)

    def _last_trusted_odom_is_fresh(self) -> bool:
        if self.state.last_valid_wall_s is None:
            return False
        if self.state.consecutive_valid < self.config.required_consecutive_valid:
            return False
        return monotonic() - self.state.last_valid_wall_s <= self.config.max_odom_age_s

    def _publish_health(self, valid: bool, ready: bool, reason: str, decision=None, force: bool = False) -> None:
        now_s = monotonic()
        if not force and now_s - self._last_health_publish_s < float(self.get_parameter("health_period_s").value):
            return
        payload = {
            "valid": valid,
            "ready": ready,
            "reason": reason,
            "vo_state": self.state.last_status_state,
            "consecutive_valid": self.state.consecutive_valid,
        }
        if decision is not None:
            payload["decision"] = asdict(decision)
        self._last_payload = payload
        self._last_health_publish_s = now_s
        self._health_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def _odom_to_transform(msg: Odometry) -> TransformStamped:
    transform = TransformStamped()
    transform.header = msg.header
    transform.child_frame_id = msg.child_frame_id
    transform.transform.translation.x = msg.pose.pose.position.x
    transform.transform.translation.y = msg.pose.pose.position.y
    transform.transform.translation.z = msg.pose.pose.position.z
    transform.transform.rotation = msg.pose.pose.orientation
    return transform


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = VslamOdometryGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
