from __future__ import annotations

import json
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import Range
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_bringup.safety_gate_core import (
    DirectionalDepthSafetyConfig,
    DirectionalDepthSafetyLatchConfig,
    DirectionalDepthSafetyLatchState,
    DirectionalDepthSafetyState,
    SafetyGateConfig,
    UltrasonicReading,
    UltrasonicSafetyConfig,
    UltrasonicSafetyLatchState,
    UltrasonicSafetyState,
    apply_motion_deadband,
    apply_directional_depth_safety,
    apply_ultrasonic_safety,
    clamp_linear_velocity,
    clamp_velocity,
    scan_directional_depth_safety_state,
    ultrasonic_safety_state,
    update_directional_depth_safety_latch,
    update_ultrasonic_safety_latch,
)


class SafetyCmdVelGate(Node):
    def __init__(self) -> None:
        super().__init__("sn15_safety_gate")
        self.declare_parameter("watchdog_timeout_s", 0.35)
        self.declare_parameter("zero_publish_period_s", 0.05)
        self.declare_parameter("state_publish_period_s", 1.0)
        self.declare_parameter("max_linear_mps", 0.12)
        self.declare_parameter("max_reverse_linear_mps", 0.0)
        self.declare_parameter("max_angular_radps", 0.25)
        self.declare_parameter("linear_deadband_mps", 0.015)
        self.declare_parameter("angular_deadband_radps", 0.06)
        self.declare_parameter("enforce_vslam_health", True)
        self.declare_parameter("vslam_health_timeout_s", 1.5)
        self.declare_parameter("require_map_pose_alignment", True)
        self.declare_parameter("map_pose_alignment_timeout_s", 1.5)
        self.declare_parameter("reject_unconfirmed_current_pose_startup", True)
        self.declare_parameter("directional_depth_safety_enabled", True)
        self.declare_parameter("directional_depth_forward_stop_distance_m", 0.46)
        self.declare_parameter("directional_depth_forward_half_angle_rad", 0.42)
        self.declare_parameter("directional_depth_forward_corridor_start_m", -0.05)
        self.declare_parameter("directional_depth_forward_corridor_stop_m", 0.85)
        self.declare_parameter("directional_depth_forward_corridor_half_width_m", 0.48)
        self.declare_parameter("directional_depth_rotation_swept_radius_m", 0.40)
        self.declare_parameter("directional_depth_min_blocked_points", 2)
        self.declare_parameter("directional_depth_block_turning_when_front_blocked", True)
        self.declare_parameter("directional_depth_trigger_consecutive_scans", 3)
        self.declare_parameter("directional_depth_release_consecutive_scans", 6)
        self.declare_parameter("ultrasonic_safety_enabled", True)
        self.declare_parameter("ultrasonic_stop_distance_m", 0.45)
        self.declare_parameter("ultrasonic_front_stop_distance_m", 0.40)
        self.declare_parameter("ultrasonic_rear_stop_distance_m", 0.20)
        self.declare_parameter("ultrasonic_default_min_range_m", 0.03)
        self.declare_parameter("ultrasonic_default_max_range_m", 4.0)
        self.declare_parameter("ultrasonic_stale_timeout_s", 0.45)
        self.declare_parameter("ultrasonic_stale_blocks_forward", False)
        self.declare_parameter("ultrasonic_trigger_consecutive_readings", 2)
        self.declare_parameter("ultrasonic_release_consecutive_readings", 4)
        self.declare_parameter("ultrasonic_topic_prefix", "/sn15/ultrasonic")
        self.declare_parameter("ultrasonic_sensor_names", ["front_left", "front_center", "front_right"])
        self.config = SafetyGateConfig(
            watchdog_timeout_s=float(self.get_parameter("watchdog_timeout_s").value),
            zero_publish_period_s=float(self.get_parameter("zero_publish_period_s").value),
            state_publish_period_s=float(self.get_parameter("state_publish_period_s").value),
            max_linear_mps=float(self.get_parameter("max_linear_mps").value),
            max_reverse_linear_mps=float(self.get_parameter("max_reverse_linear_mps").value),
            max_angular_radps=float(self.get_parameter("max_angular_radps").value),
            linear_deadband_mps=float(self.get_parameter("linear_deadband_mps").value),
            angular_deadband_radps=float(self.get_parameter("angular_deadband_radps").value),
        )
        self.config.validate()
        self.depth_config = DirectionalDepthSafetyConfig(
            enabled=bool(self.get_parameter("directional_depth_safety_enabled").value),
            forward_stop_distance_m=float(self.get_parameter("directional_depth_forward_stop_distance_m").value),
            forward_half_angle_rad=float(self.get_parameter("directional_depth_forward_half_angle_rad").value),
            forward_corridor_start_m=float(self.get_parameter("directional_depth_forward_corridor_start_m").value),
            forward_corridor_stop_m=float(self.get_parameter("directional_depth_forward_corridor_stop_m").value),
            forward_corridor_half_width_m=float(
                self.get_parameter("directional_depth_forward_corridor_half_width_m").value
            ),
            rotation_swept_radius_m=float(self.get_parameter("directional_depth_rotation_swept_radius_m").value),
            min_blocked_points=int(self.get_parameter("directional_depth_min_blocked_points").value),
            block_turning_when_front_blocked=bool(
                self.get_parameter("directional_depth_block_turning_when_front_blocked").value
            ),
        )
        self.depth_config.validate()
        self.depth_latch_config = DirectionalDepthSafetyLatchConfig(
            trigger_consecutive_scans=int(self.get_parameter("directional_depth_trigger_consecutive_scans").value),
            release_consecutive_scans=int(self.get_parameter("directional_depth_release_consecutive_scans").value),
        )
        self.depth_latch_config.validate()
        self.ultrasonic_config = UltrasonicSafetyConfig(
            enabled=bool(self.get_parameter("ultrasonic_safety_enabled").value),
            stop_distance_m=float(self.get_parameter("ultrasonic_stop_distance_m").value),
            front_stop_distance_m=float(self.get_parameter("ultrasonic_front_stop_distance_m").value),
            rear_stop_distance_m=float(self.get_parameter("ultrasonic_rear_stop_distance_m").value),
            stale_timeout_s=float(self.get_parameter("ultrasonic_stale_timeout_s").value),
            stale_blocks_forward=bool(self.get_parameter("ultrasonic_stale_blocks_forward").value),
            trigger_consecutive_readings=int(self.get_parameter("ultrasonic_trigger_consecutive_readings").value),
            release_consecutive_readings=int(self.get_parameter("ultrasonic_release_consecutive_readings").value),
        )
        self.ultrasonic_config.validate()
        self._estopped = False
        self._estop_reason = ""
        self._last_input_s: float | None = None
        self._last_state_publish_s = 0.0
        self._last_state_payload: dict[str, object] = {}
        self._last_vslam_health_s: float | None = None
        self._vslam_ready = False
        self._vslam_reason = "VSLAM gate has not published health"
        self._last_map_pose_alignment_s: float | None = None
        self._map_pose_ready = False
        self._map_pose_source_kind = ""
        self._map_pose_has_explicit_alignment = False
        self._map_pose_reason = "map pose alignment has not published"
        self._depth_state: DirectionalDepthSafetyState | None = None
        self._depth_latch = DirectionalDepthSafetyLatchState()
        self._ultrasonic_state: UltrasonicSafetyState | None = None
        self._ultrasonic_latch = UltrasonicSafetyLatchState()
        self._ultrasonic_readings: dict[str, tuple[UltrasonicReading, float]] = {}
        self._ultrasonic_sensor_names = tuple(str(name) for name in self.get_parameter("ultrasonic_sensor_names").value)
        ultrasonic_topic_prefix = str(self.get_parameter("ultrasonic_topic_prefix").value).rstrip("/")
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel_out", 10)
        state_qos = QoSProfile(depth=1)
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._cmd_sub = self.create_subscription(Twist, "cmd_vel_in", self._on_cmd_vel, 10)
        self._scan_sub = self.create_subscription(LaserScan, "obstacle_scan", self._on_obstacle_scan, qos_profile_sensor_data)
        for sensor_name in self._ultrasonic_sensor_names:
            self.create_subscription(
                Range,
                f"{ultrasonic_topic_prefix}/{sensor_name}",
                lambda msg, name=sensor_name: self._on_ultrasonic_range(name, msg),
                qos_profile_sensor_data,
            )
        self._estop_sub = self.create_subscription(Bool, "~/estop_cmd", self._on_estop_cmd, 10)
        self._reset_sub = self.create_subscription(Bool, "~/reset_cmd", self._on_reset_cmd, 10)
        self._vslam_health_sub = self.create_subscription(String, "/sn15_vslam_gate/health", self._on_vslam_health, state_qos)
        map_pose_qos = QoSProfile(depth=1)
        self._map_pose_alignment_sub = self.create_subscription(
            String,
            "/sn15_map_odom_anchor/state",
            self._on_map_pose_alignment,
            map_pose_qos,
        )
        self._estop_srv = self.create_service(Trigger, "~/estop", self._on_estop)
        self._reset_srv = self.create_service(Trigger, "~/reset", self._on_reset)
        self._timer = self.create_timer(self.config.zero_publish_period_s, self._on_timer)
        self._publish_zero()
        self._publish_state("ready")

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_input_s = monotonic()
        if self._estopped:
            self._publish_zero()
            self._publish_state("blocked", detail=self._estop_reason)
            return
        readiness_ok, readiness_reason = self._motion_readiness()
        if not readiness_ok:
            self._publish_zero()
            self._publish_state("readiness_blocked", detail=readiness_reason)
            return
        limited = self._clamp_twist(msg)
        limited.linear.x, limited.angular.z, depth_blocked = apply_directional_depth_safety(
            float(limited.linear.x),
            float(limited.angular.z),
            depth_state=self._depth_state,
            config=self.depth_config,
            front_blocked_override=self._depth_latch.blocked if self._depth_state is not None else None,
        )
        self._refresh_ultrasonic_state()
        limited.linear.x, limited.angular.z, ultrasonic_blocked = apply_ultrasonic_safety(
            float(limited.linear.x),
            float(limited.angular.z),
            ultrasonic_state=self._ultrasonic_state,
            latched_blocked=self._ultrasonic_latch.blocked,
            config=self.ultrasonic_config,
        )
        limited.linear.x, limited.angular.z = apply_motion_deadband(
            float(limited.linear.x),
            float(limited.angular.z),
            config=self.config,
        )
        self._cmd_pub.publish(limited)
        depth_fields: dict[str, object] = {}
        if self._depth_state is not None:
            depth_fields = {
                "front_depth_min_m": self._depth_state.min_front_range_m,
                "front_depth_blocked_points": self._depth_state.blocked_points,
                "front_depth_valid_points": self._depth_state.valid_points,
                "corridor_depth_min_m": self._depth_state.min_corridor_range_m,
                "corridor_depth_blocked_points": self._depth_state.corridor_blocked_points,
                "rotation_depth_min_m": self._depth_state.min_rotation_range_m,
                "rotation_depth_blocked_points": self._depth_state.rotation_blocked_points,
                "raw_front_depth_blocked": self._depth_state.front_blocked,
                "latched_front_depth_blocked": self._depth_latch.blocked,
                "front_depth_trigger_count": self._depth_latch.trigger_count,
                "front_depth_release_count": self._depth_latch.release_count,
            }
        ultrasonic_fields: dict[str, object] = {}
        if self._ultrasonic_state is not None:
            ultrasonic_fields = {
                "ultrasonic_min_m": self._ultrasonic_state.min_range_m,
                "ultrasonic_fresh_sensor_count": self._ultrasonic_state.fresh_sensor_count,
                "ultrasonic_stale_sensor_count": self._ultrasonic_state.stale_sensor_count,
                "ultrasonic_blocked_sensor_count": self._ultrasonic_state.blocked_sensor_count,
                "ultrasonic_blocked_sensors": list(self._ultrasonic_state.blocked_sensors),
                "ultrasonic_stale_sensors": list(self._ultrasonic_state.stale_sensors),
                "raw_ultrasonic_blocked": self._ultrasonic_state.blocked,
                "latched_ultrasonic_blocked": self._ultrasonic_latch.blocked,
                "ultrasonic_trigger_count": self._ultrasonic_latch.trigger_count,
                "ultrasonic_release_count": self._ultrasonic_latch.release_count,
            }
        self._publish_state(
            "ultrasonic_blocked"
            if ultrasonic_blocked
            else "directional_depth_blocked"
            if depth_blocked
            else "forwarded",
            linear_x=limited.linear.x,
            angular_z=limited.angular.z,
            raw_linear_x=msg.linear.x,
            raw_angular_z=msg.angular.z,
            clamped=limited.linear.x != msg.linear.x or limited.angular.z != msg.angular.z,
            **depth_fields,
            **ultrasonic_fields,
        )

    def _on_obstacle_scan(self, msg: LaserScan) -> None:
        if not self.depth_config.enabled:
            self._depth_state = None
            self._depth_latch = DirectionalDepthSafetyLatchState()
            return
        self._depth_state = scan_directional_depth_safety_state(
            tuple(float(value) for value in msg.ranges),
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
            config=self.depth_config,
        )
        self._depth_latch = update_directional_depth_safety_latch(
            self._depth_latch,
            raw_blocked=self._depth_state.front_blocked,
            config=self.depth_latch_config,
        )

    def _on_ultrasonic_range(self, name: str, msg: Range) -> None:
        min_range_m = float(msg.min_range)
        max_range_m = float(msg.max_range)
        default_min_range_m = float(self.get_parameter("ultrasonic_default_min_range_m").value)
        default_max_range_m = float(self.get_parameter("ultrasonic_default_max_range_m").value)
        if min_range_m <= 0.0:
            min_range_m = default_min_range_m
        if max_range_m <= min_range_m:
            max_range_m = default_max_range_m
        self._ultrasonic_readings[name] = (
            UltrasonicReading(
                name=name,
                range_m=float(msg.range),
                min_range_m=min_range_m,
                max_range_m=max_range_m,
                age_s=0.0,
            ),
            monotonic(),
        )
        self._refresh_ultrasonic_state()

    def _refresh_ultrasonic_state(self) -> None:
        now_s = monotonic()
        readings: list[UltrasonicReading] = []
        for name, (reading, received_s) in self._ultrasonic_readings.items():
            age_s = max(0.0, now_s - received_s)
            readings.append(
                UltrasonicReading(
                    name=name,
                    range_m=reading.range_m,
                    min_range_m=reading.min_range_m,
                    max_range_m=reading.max_range_m,
                    age_s=age_s,
                )
            )
        self._ultrasonic_state = ultrasonic_safety_state(
            tuple(readings),
            expected_sensor_names=self._ultrasonic_sensor_names,
            config=self.ultrasonic_config,
        )
        self._ultrasonic_latch = update_ultrasonic_safety_latch(
            self._ultrasonic_latch,
            raw_blocked=self._ultrasonic_state.blocked,
            config=self.ultrasonic_config,
        )

    def _on_timer(self) -> None:
        if self._estopped:
            self._publish_zero()
            self._publish_state("estopped", detail=self._estop_reason, force=False)
            return
        readiness_ok, readiness_reason = self._motion_readiness()
        if not readiness_ok:
            self._publish_zero()
            self._publish_state("readiness_blocked", detail=readiness_reason, force=False)
            return
        if self._last_input_s is None:
            self._publish_zero()
            self._publish_state("watchdog_zero", detail="no cmd_vel received", force=False)
            return
        elapsed_s = monotonic() - self._last_input_s
        if elapsed_s > self.config.watchdog_timeout_s:
            self._publish_zero()
            self._publish_state("watchdog_zero", elapsed_s=elapsed_s, force=False)

    def _on_estop_cmd(self, msg: Bool) -> None:
        if not msg.data:
            return
        self._latch_estop("software estop topic")

    def _on_reset_cmd(self, msg: Bool) -> None:
        if not msg.data:
            return
        self._reset_estop()

    def _on_vslam_health(self, msg: String) -> None:
        if not bool(self.get_parameter("enforce_vslam_health").value):
            return
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._vslam_ready = False
            self._vslam_reason = "VSLAM health JSON invalid"
            self._last_vslam_health_s = monotonic()
            return
        self._vslam_ready = bool(payload.get("ready", False))
        self._vslam_reason = str(payload.get("reason", "VSLAM gate not ready"))
        self._last_vslam_health_s = monotonic()

    def _on_map_pose_alignment(self, msg: String) -> None:
        if not bool(self.get_parameter("require_map_pose_alignment").value):
            return
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._map_pose_ready = False
            self._map_pose_reason = "map pose alignment JSON invalid"
            self._last_map_pose_alignment_s = monotonic()
            return
        self._map_pose_ready = bool(payload.get("ready", False))
        self._map_pose_source_kind = str(payload.get("persisted_map_base_source_kind", ""))
        self._map_pose_has_explicit_alignment = payload.get("last_initialpose_wall_time_s") is not None
        if not self._map_pose_ready:
            self._map_pose_reason = "map->odom anchor is not ready"
        elif (
            bool(self.get_parameter("reject_unconfirmed_current_pose_startup").value)
            and self._map_pose_source_kind == "current_pose"
            and not self._map_pose_has_explicit_alignment
        ):
            self._map_pose_reason = "map pose restored from last-known current_pose; use RViz 2D Pose Estimate or reset to saved home"
        else:
            self._map_pose_reason = "ready"
        self._last_map_pose_alignment_s = monotonic()

    def _on_estop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._latch_estop("software estop service")
        response.success = True
        response.message = "software e-stop latched"
        return response

    def _on_reset(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._reset_estop()
        response.success = True
        response.message = "software e-stop reset; waiting for fresh cmd_vel"
        return response

    def _latch_estop(self, reason: str) -> None:
        self._estopped = True
        self._estop_reason = reason
        self._publish_zero()
        self._publish_state("estopped", detail=self._estop_reason)

    def _reset_estop(self) -> None:
        self._estopped = False
        self._estop_reason = ""
        self._last_input_s = None
        self._publish_zero()
        self._publish_state("reset")

    def _motion_readiness(self) -> tuple[bool, str]:
        if not bool(self.get_parameter("enforce_vslam_health").value):
            vslam_ready = True
            vslam_reason = "ready"
        elif self._last_vslam_health_s is None:
            vslam_ready = False
            vslam_reason = "VSLAM gate has not published health"
        else:
            age_s = monotonic() - self._last_vslam_health_s
            timeout_s = float(self.get_parameter("vslam_health_timeout_s").value)
            if age_s > timeout_s:
                vslam_ready = False
                vslam_reason = f"VSLAM gate health is stale: {age_s:.3f}s"
            elif not self._vslam_ready:
                vslam_ready = False
                vslam_reason = f"VSLAM gate not ready: {self._vslam_reason}"
            else:
                vslam_ready = True
                vslam_reason = "ready"
        if not vslam_ready:
            return False, vslam_reason
        if not bool(self.get_parameter("require_map_pose_alignment").value):
            return True, "ready"
        if self._last_map_pose_alignment_s is None:
            return False, "map pose alignment has not published"
        age_s = monotonic() - self._last_map_pose_alignment_s
        timeout_s = float(self.get_parameter("map_pose_alignment_timeout_s").value)
        if age_s > timeout_s:
            return False, f"map pose alignment is stale: {age_s:.3f}s"
        if not self._map_pose_ready or self._map_pose_reason != "ready":
            return False, self._map_pose_reason
        return True, "ready"

    def _publish_zero(self) -> None:
        self._cmd_pub.publish(Twist())

    def _clamp_twist(self, msg: Twist) -> Twist:
        limited = Twist()
        limited.linear.x = clamp_linear_velocity(
            float(msg.linear.x),
            self.config.max_linear_mps,
            self.config.max_reverse_linear_mps,
        )
        limited.linear.y = 0.0
        limited.linear.z = 0.0
        limited.angular.x = 0.0
        limited.angular.y = 0.0
        limited.angular.z = clamp_velocity(float(msg.angular.z), self.config.max_angular_radps)
        return limited

    def _publish_state(self, state: str, force: bool = True, **fields: object) -> None:
        now_s = monotonic()
        if not force and now_s - self._last_state_publish_s < self.config.state_publish_period_s:
            return
        payload = {
            "state": state,
            "estopped": self._estopped,
            "reason": self._estop_reason,
            **fields,
        }
        self._last_state_payload = payload
        self._last_state_publish_s = now_s
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SafetyCmdVelGate()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
