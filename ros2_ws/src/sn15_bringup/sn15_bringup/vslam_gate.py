from __future__ import annotations

from dataclasses import asdict
from copy import deepcopy
import json
from time import monotonic

from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Twist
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
        self._last_trusted_odom: Odometry | None = None
        self._last_output_publish_wall_s: float | None = None
        self._latest_cmd: Twist | None = None
        self._latest_cmd_wall_s: float | None = None
        self._pure_rotation_anchor_xy: tuple[float, float] | None = None
        self._suppressed_rotation_translation_count = 0
        self._odom_pub = self.create_publisher(Odometry, "odometry", 20)
        health_qos = QoSProfile(depth=1)
        health_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._health_pub = self.create_publisher(String, "health", health_qos)
        self._tf_broadcaster = TransformBroadcaster(self)
        sensor_qos = QoSProfile(depth=20)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self._odom_sub = self.create_subscription(Odometry, "raw_odometry", self._on_odometry, sensor_qos)
        self._status_sub = self.create_subscription(VisualSlamStatus, "status", self._on_status, sensor_qos)
        self._cmd_sub = self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self._timer = self.create_timer(float(self.get_parameter("health_period_s").value), self._on_timer)
        tf_republish_period_s = float(self.get_parameter("tf_republish_period_s").value)
        self._tf_republish_timer = None
        if tf_republish_period_s > 0.0:
            self._tf_republish_timer = self.create_timer(tf_republish_period_s, self._on_tf_republish_timer)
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
        self.declare_parameter("max_absolute_position_m", 0.0)
        self.declare_parameter("max_distance_from_start_m", 0.0)
        self.declare_parameter("reseed_after_invalid_s", 2.0)
        self.declare_parameter("allow_automatic_reseed", True)
        self.declare_parameter("health_period_s", 0.5)
        self.declare_parameter("tf_republish_period_s", 0.05)
        self.declare_parameter("max_tf_republish_age_s", 0.75)
        self.declare_parameter("max_publish_rate_hz", 0.0)
        self.declare_parameter("republish_held_odometry", True)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("motion_command_timeout_s", 0.50)
        self.declare_parameter("pure_rotation_linear_epsilon_mps", 0.02)
        self.declare_parameter("pure_rotation_angular_min_radps", 0.04)
        self.declare_parameter("pure_rotation_max_xy_drift_m", 0.08)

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
            max_absolute_position_m=float(self.get_parameter("max_absolute_position_m").value),
            max_distance_from_start_m=float(self.get_parameter("max_distance_from_start_m").value),
            reseed_after_invalid_s=float(self.get_parameter("reseed_after_invalid_s").value),
            allow_automatic_reseed=bool(self.get_parameter("allow_automatic_reseed").value),
        )

    def _on_status(self, msg: VisualSlamStatus) -> None:
        self.state.update_status(int(msg.vo_state))

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._latest_cmd = msg
        self._latest_cmd_wall_s = monotonic()

    def _on_odometry(self, msg: Odometry) -> None:
        msg = self._suppress_pure_rotation_xy_drift(msg)
        now_ros_s = self.get_clock().now().nanoseconds / 1_000_000_000.0
        decision = self.state.evaluate(msg, now_ros_s=now_ros_s)
        if not decision.valid:
            ready = self._last_trusted_odom_is_fresh()
            reason = decision.reason if not ready else f"holding last trusted odometry; rejected sample: {decision.reason}"
            self._publish_health(False, ready, reason, decision=decision, force=False)
            return
        self._last_trusted_odom = deepcopy(msg)
        self._publish_trusted_odometry_and_tf(msg, restamp=True)
        self._publish_health(True, decision.ready, decision.reason, decision=decision, force=False)

    def _suppress_pure_rotation_xy_drift(self, msg: Odometry) -> Odometry:
        if not self._commanded_pure_rotation_is_fresh():
            self._pure_rotation_anchor_xy = None
            return msg
        raw_x = float(msg.pose.pose.position.x)
        raw_y = float(msg.pose.pose.position.y)
        if self._pure_rotation_anchor_xy is None:
            self._pure_rotation_anchor_xy = (raw_x, raw_y)
            return msg
        anchor_x, anchor_y = self._pure_rotation_anchor_xy
        dx = raw_x - anchor_x
        dy = raw_y - anchor_y
        drift_m = (dx * dx + dy * dy) ** 0.5
        max_drift_m = float(self.get_parameter("pure_rotation_max_xy_drift_m").value)
        if drift_m <= max_drift_m or self._last_trusted_odom is None:
            return msg
        sanitized = deepcopy(msg)
        sanitized.pose.pose.position.x = self._last_trusted_odom.pose.pose.position.x
        sanitized.pose.pose.position.y = self._last_trusted_odom.pose.pose.position.y
        sanitized.twist.twist.linear.x = 0.0
        sanitized.twist.twist.linear.y = 0.0
        self._suppressed_rotation_translation_count += 1
        return sanitized

    def _commanded_pure_rotation_is_fresh(self) -> bool:
        if self._latest_cmd is None or self._latest_cmd_wall_s is None:
            return False
        if monotonic() - self._latest_cmd_wall_s > float(self.get_parameter("motion_command_timeout_s").value):
            return False
        linear_eps = float(self.get_parameter("pure_rotation_linear_epsilon_mps").value)
        angular_min = float(self.get_parameter("pure_rotation_angular_min_radps").value)
        return (
            abs(float(self._latest_cmd.linear.x)) <= linear_eps
            and abs(float(self._latest_cmd.linear.y)) <= linear_eps
            and abs(float(self._latest_cmd.angular.z)) >= angular_min
        )

    def _on_timer(self) -> None:
        if self.state.last_valid_wall_s is None:
            self._publish_health(False, False, "no valid visual_slam odometry received", force=False)
            return
        age_s = monotonic() - self.state.last_valid_wall_s
        if age_s > self.config.max_odom_age_s:
            self.state.consecutive_valid = 0
            self._publish_health(False, False, f"valid visual_slam odometry timeout: {age_s:.3f}s", force=False)

    def _on_tf_republish_timer(self) -> None:
        if self._last_trusted_odom is None or self.state.last_valid_wall_s is None:
            return
        age_s = monotonic() - self.state.last_valid_wall_s
        max_hold_age_s = min(
            float(self.get_parameter("max_tf_republish_age_s").value),
            self.config.max_odom_age_s,
        )
        if age_s > max_hold_age_s:
            return
        held_odom = deepcopy(self._last_trusted_odom)
        self._publish_trusted_odometry_and_tf(
            held_odom,
            restamp=True,
            publish_odometry=bool(self.get_parameter("republish_held_odometry").value),
        )

    def _publish_trusted_odometry_and_tf(
        self,
        msg: Odometry,
        *,
        restamp: bool,
        publish_odometry: bool = True,
    ) -> None:
        if not self._output_rate_allows_publish():
            return
        if restamp:
            msg.header.stamp = self.get_clock().now().to_msg()
        if publish_odometry:
            self._odom_pub.publish(msg)
        if bool(self.get_parameter("publish_tf").value):
            self._tf_broadcaster.sendTransform(_odom_to_transform(msg))

    def _output_rate_allows_publish(self) -> bool:
        max_rate_hz = float(self.get_parameter("max_publish_rate_hz").value)
        if max_rate_hz <= 0.0:
            return True
        now_s = monotonic()
        if self._last_output_publish_wall_s is None:
            self._last_output_publish_wall_s = now_s
            return True
        min_period_s = 1.0 / max_rate_hz
        if now_s - self._last_output_publish_wall_s < min_period_s:
            return False
        self._last_output_publish_wall_s = now_s
        return True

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
            "held_odometry_available": self._last_trusted_odom is not None,
            "suppressed_rotation_translation_count": self._suppressed_rotation_translation_count,
        }
        if self.state.last_valid_wall_s is not None:
            payload["held_odometry_age_s"] = monotonic() - self.state.last_valid_wall_s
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
