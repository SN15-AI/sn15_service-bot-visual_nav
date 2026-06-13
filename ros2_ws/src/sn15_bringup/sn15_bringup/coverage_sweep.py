from __future__ import annotations

from dataclasses import asdict
import json
import math
from pathlib import Path
from time import monotonic

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool
from std_msgs.msg import String

from sn15_bringup.coverage_sweep_core import (
    CoverageSweepConfig,
    CoverageSweepState,
    SectorClearance,
    SweepPose,
    is_executable_motion,
    is_fail_closed_stop_scan,
    scan_sector_clearance,
    update_coverage_sweep,
)


CONFIRM_TOKEN = "SN15_COVERAGE_SWEEP"


class CoverageSweepNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_coverage_sweep")
        self.declare_parameter("enabled", False)
        self.declare_parameter("confirm", "")
        self.declare_parameter("output_dir", "data/runs/ros_coverage_sweep")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        dynamic = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("segment_distance_m", 3.0, dynamic)
        self.declare_parameter("turn_on_segment_distance", False)
        self.declare_parameter("linear_mps", 0.05, dynamic)
        self.declare_parameter("angular_radps", 0.18, dynamic)
        self.declare_parameter("turn_angle_rad", math.pi / 2.0, dynamic)
        self.declare_parameter("min_front_clearance_m", 0.80, dynamic)
        self.declare_parameter("min_turn_clearance_m", 0.45, dynamic)
        self.declare_parameter("min_front_obstacle_bins", 5)
        self.declare_parameter("min_turn_obstacle_bins", 5)
        self.declare_parameter("turn_until_front_clear", True)
        self.declare_parameter("min_clear_turn_angle_rad", 0.25, dynamic)
        self.declare_parameter("max_turn_duration_s", 22.0, dynamic)
        self.declare_parameter("min_turn_progress_duration_s", 2.5, dynamic)
        self.declare_parameter("min_turn_progress_yaw_rad", 0.08, dynamic)
        self.declare_parameter("min_turn_progress_imu_rad", 0.08, dynamic)
        self.declare_parameter("escape_reverse_enabled", True)
        self.declare_parameter("escape_after_short_turns", 3)
        self.declare_parameter("escape_short_forward_distance_m", 0.35, dynamic)
        self.declare_parameter("escape_reverse_distance_m", 0.35, dynamic)
        self.declare_parameter("escape_reverse_mps", 0.035, dynamic)
        self.declare_parameter("escape_reverse_timeout_s", 20.0, dynamic)
        self.declare_parameter("max_escape_recovery_cycles", 2)
        self.declare_parameter("breadcrumb_spacing_m", 0.25, dynamic)
        self.declare_parameter("max_breadcrumbs", 80)
        self.declare_parameter("backtrack_distance_m", 0.90, dynamic)
        self.declare_parameter("backtrack_mps", 0.035, dynamic)
        self.declare_parameter("backtrack_timeout_s", 35.0, dynamic)
        self.declare_parameter("max_duration_s", 300.0, dynamic)
        self.declare_parameter("max_total_distance_m", 18.0, dynamic)
        self.declare_parameter("max_segments", 32)
        self.declare_parameter("max_odom_age_s", 0.5, dynamic)
        self.declare_parameter("max_scan_age_s", 0.5, dynamic)
        self.declare_parameter("max_depth_health_age_s", 0.75, dynamic)
        self.declare_parameter("max_imu_age_s", 0.5, dynamic)
        self.declare_parameter("drive_ack_grace_s", 0.5, dynamic)
        self.declare_parameter("require_drive_ack", True)
        self.declare_parameter("safety_filter_grace_s", 5.0, dynamic)
        self.declare_parameter("safety_startup_grace_s", 3.0, dynamic)
        self.declare_parameter("executable_linear_deadband_mps", 0.015, dynamic)
        self.declare_parameter("executable_angular_deadband_radps", 0.06, dynamic)
        self.declare_parameter("period_s", 0.05, dynamic)
        self.declare_parameter("shutdown_on_terminal_state", False)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.confirm = str(self.get_parameter("confirm").value)
        if self.enabled and self.confirm != CONFIRM_TOKEN:
            raise ValueError(f"enabled coverage sweep requires confirm={CONFIRM_TOKEN}")
        self.config = CoverageSweepConfig(
            segment_distance_m=float(self.get_parameter("segment_distance_m").value),
            turn_on_segment_distance=bool(self.get_parameter("turn_on_segment_distance").value),
            linear_mps=float(self.get_parameter("linear_mps").value),
            angular_radps=float(self.get_parameter("angular_radps").value),
            turn_angle_rad=float(self.get_parameter("turn_angle_rad").value),
            min_front_clearance_m=float(self.get_parameter("min_front_clearance_m").value),
            min_turn_clearance_m=float(self.get_parameter("min_turn_clearance_m").value),
            min_front_obstacle_bins=int(self.get_parameter("min_front_obstacle_bins").value),
            min_turn_obstacle_bins=int(self.get_parameter("min_turn_obstacle_bins").value),
            turn_until_front_clear=bool(self.get_parameter("turn_until_front_clear").value),
            min_clear_turn_angle_rad=float(self.get_parameter("min_clear_turn_angle_rad").value),
            max_turn_duration_s=float(self.get_parameter("max_turn_duration_s").value),
            min_turn_progress_duration_s=float(self.get_parameter("min_turn_progress_duration_s").value),
            min_turn_progress_yaw_rad=float(self.get_parameter("min_turn_progress_yaw_rad").value),
            min_turn_progress_imu_rad=float(self.get_parameter("min_turn_progress_imu_rad").value),
            escape_reverse_enabled=bool(self.get_parameter("escape_reverse_enabled").value),
            escape_after_short_turns=int(self.get_parameter("escape_after_short_turns").value),
            escape_short_forward_distance_m=float(self.get_parameter("escape_short_forward_distance_m").value),
            escape_reverse_distance_m=float(self.get_parameter("escape_reverse_distance_m").value),
            escape_reverse_mps=float(self.get_parameter("escape_reverse_mps").value),
            escape_reverse_timeout_s=float(self.get_parameter("escape_reverse_timeout_s").value),
            max_escape_recovery_cycles=int(self.get_parameter("max_escape_recovery_cycles").value),
            breadcrumb_spacing_m=float(self.get_parameter("breadcrumb_spacing_m").value),
            max_breadcrumbs=int(self.get_parameter("max_breadcrumbs").value),
            backtrack_distance_m=float(self.get_parameter("backtrack_distance_m").value),
            backtrack_mps=float(self.get_parameter("backtrack_mps").value),
            backtrack_timeout_s=float(self.get_parameter("backtrack_timeout_s").value),
            max_duration_s=float(self.get_parameter("max_duration_s").value),
            max_total_distance_m=float(self.get_parameter("max_total_distance_m").value),
            max_segments=int(self.get_parameter("max_segments").value),
        )
        self.config.validate()
        self.output_dir = Path(str(self.get_parameter("output_dir").value)).expanduser()
        if not self.output_dir.is_absolute():
            self.output_dir = Path.cwd() / self.output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._state_log = (self.output_dir / "coverage_state.jsonl").open("a", encoding="utf-8")

        self.state = CoverageSweepState()
        self._started_s = monotonic()
        self._odom: Odometry | None = None
        self._odom_s = 0.0
        self._scan: LaserScan | None = None
        self._scan_s = 0.0
        self._imu: Imu | None = None
        self._imu_s = 0.0
        self._imu_turn_motion_rad = 0.0
        self._last_imu_motion_s = 0.0
        self._depth_health_ready = False
        self._depth_health_s = 0.0
        self._depth_health_payload: dict[str, object] | None = None
        self._home_saved = False
        self._safety_ready = False
        self._safety_reason = "waiting for safety gate state"
        self._last_safety_payload: dict[str, object] | None = None
        self._last_reset_request_s = 0.0
        self._fault_estop_sent = False
        self._terminal_shutdown_requested = False
        self._last_nonzero_command_s = 0.0
        self._last_nonzero_safe_command_s = 0.0
        self._last_drive_ack_s = 0.0
        self._last_drive_ack_payload: dict[str, object] | None = None

        self.cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.reset_pub = self.create_publisher(Bool, "/sn15_safety_gate/reset_cmd", 10)
        self.estop_pub = self.create_publisher(Bool, "/sn15_safety_gate/estop_cmd", 10)
        self.create_subscription(Odometry, "/sn15_vslam_gate/odometry", self._on_odom, 10)
        self.create_subscription(LaserScan, "/oak/rgbd/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "/oak/imu/data", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(String, "/sn15_depth_scan_projector/state", self._on_depth_health, 10)
        self.create_subscription(String, "/sn15_safety_gate/state", self._on_safety_state, 10)
        self.create_subscription(String, "/sn15_drive_bridge/state", self._on_drive_bridge_state, 10)
        self.create_subscription(Twist, "/sn15/safe_cmd_vel", self._on_safe_cmd_vel, 10)
        self.create_timer(float(self.get_parameter("period_s").value), self._tick)
        self.get_logger().info(
            f"SN15 coverage sweep started enabled={self.enabled} output_dir={self.output_dir} cmd_vel_topic={self.cmd_vel_topic}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg
        self._odom_s = monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg
        self._scan_s = monotonic()

    def _on_imu(self, msg: Imu) -> None:
        now_s = monotonic()
        if self._last_imu_motion_s > 0.0:
            dt_s = max(0.0, min(0.2, now_s - self._last_imu_motion_s))
            self._imu_turn_motion_rad += abs(float(msg.angular_velocity.z)) * dt_s
        self._last_imu_motion_s = now_s
        self._imu = msg
        self._imu_s = now_s

    def _on_depth_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._depth_health_ready = False
            self._depth_health_payload = {"status": "invalid_json"}
            self._depth_health_s = monotonic()
            return
        self._depth_health_payload = payload
        self._depth_health_ready = bool(payload.get("ready", False))
        self._depth_health_s = monotonic()

    def _on_safety_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._safety_ready = False
            self._safety_reason = "invalid safety gate state JSON"
            self._last_safety_payload = {"state": "invalid_json"}
            return
        self._last_safety_payload = payload
        self._safety_ready = not bool(payload.get("estopped", True))
        self._safety_reason = str(payload.get("reason", ""))

    def _on_drive_bridge_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        result = payload.get("result", {}) if isinstance(payload, dict) else {}
        if not isinstance(result, dict):
            return
        linear = float(result.get("linear_mps") or 0.0)
        angular = float(result.get("angular_radps") or 0.0)
        backend = str(result.get("backend") or "")
        if bool(result.get("accepted")) and backend and backend != "null" and self._is_executable_motion(linear, angular):
            self._last_drive_ack_s = monotonic()
            self._last_drive_ack_payload = payload

    def _on_safe_cmd_vel(self, msg: Twist) -> None:
        if self._is_executable_motion(float(msg.linear.x), float(msg.angular.z)):
            self._last_nonzero_safe_command_s = monotonic()

    def _tick(self) -> None:
        if not self.enabled:
            self._publish_state("disabled", 0.0, 0.0, None)
            return
        now_s = monotonic()
        if self._odom is None or now_s - self._odom_s > float(self.get_parameter("max_odom_age_s").value):
            self._publish_zero("waiting_for_fresh_odom")
            return
        if self._scan is None or now_s - self._scan_s > float(self.get_parameter("max_scan_age_s").value):
            self._publish_zero("waiting_for_fresh_scan")
            return
        if self._depth_health_payload is None or now_s - self._depth_health_s > float(self.get_parameter("max_depth_health_age_s").value):
            self._publish_zero("waiting_for_fresh_depth_health")
            return
        if not self._depth_health_ready:
            status = str(self._depth_health_payload.get("status", "not_ready"))
            reason = str(self._depth_health_payload.get("reason", status))
            self._publish_zero(f"waiting_for_valid_depth:{reason}")
            return
        if self._imu is None or now_s - self._imu_s > float(self.get_parameter("max_imu_age_s").value):
            self._publish_zero("waiting_for_fresh_imu")
            return
        if not self._safety_ready:
            startup_grace_s = float(self.get_parameter("safety_startup_grace_s").value)
            if self._last_nonzero_command_s <= 0.0 and now_s - self._started_s <= startup_grace_s:
                if now_s - self._last_reset_request_s >= 0.5:
                    self.reset_pub.publish(Bool(data=True))
                    self._last_reset_request_s = now_s
                self._publish_zero(f"resetting_safety_gate:{self._safety_reason or 'startup'}")
                return
            if self._safety_reason not in {"startup latch", ""}:
                self.state = CoverageSweepState(**{**self.state.__dict__, "mode": "fault", "fault": self._safety_reason})
                self._publish_zero(f"safety_gate_estopped:{self._safety_reason}")
                self.enabled = False
                if bool(self.get_parameter("shutdown_on_terminal_state").value):
                    self.get_logger().info("coverage sweep stopped because safety gate latched; shutting down launch")
                    self._terminal_shutdown_requested = True
                return
            if now_s - self._last_reset_request_s >= 0.5:
                self.reset_pub.publish(Bool(data=True))
                self._last_reset_request_s = now_s
            self._publish_zero("resetting_safety_gate")
            return
        motion_pipeline_fault = self._motion_pipeline_fault(now_s)
        if motion_pipeline_fault:
            self.state = CoverageSweepState(**{**self.state.__dict__, "mode": "fault", "fault": motion_pipeline_fault})
            reason = "drive_bridge_ack_timeout" if "drive bridge" in motion_pipeline_fault else "safety_filter_timeout"
            self._publish_zero(reason)
            self.estop_pub.publish(Bool(data=True))
            self._fault_estop_sent = True
            self.enabled = False
            if bool(self.get_parameter("shutdown_on_terminal_state").value):
                self.get_logger().info(f"coverage sweep stopped because {motion_pipeline_fault}; shutting down launch")
                self._terminal_shutdown_requested = True
            return

        pose = _pose_from_odom(self._odom)
        if not self._home_saved:
            self._save_home_pose(pose)
            self._home_saved = True
        scan = self._scan
        if is_fail_closed_stop_scan(
            tuple(float(value) for value in scan.ranges),
            range_min=float(scan.range_min),
        ):
            self._publish_zero("waiting_for_real_depth_scan")
            return
        clearance = scan_sector_clearance(
            tuple(float(value) for value in scan.ranges),
            angle_min=float(scan.angle_min),
            angle_increment=float(scan.angle_increment),
            range_min=float(scan.range_min),
            range_max=float(scan.range_max),
            config=self.config,
        )
        clearance = self._clearance_with_safety_gate_block(clearance)
        self.state, linear_mps, angular_radps, reason = update_coverage_sweep(
            self.state,
            pose=pose,
            clearance=clearance,
            elapsed_s=now_s - self._started_s,
            config=self.config,
            imu_turn_motion_rad=self._imu_turn_motion_rad,
        )
        twist = Twist()
        twist.linear.x = linear_mps
        twist.angular.z = angular_radps
        self.cmd_pub.publish(twist)
        if self._is_executable_motion(linear_mps, angular_radps):
            if self._last_nonzero_command_s <= 0.0 or self._last_drive_ack_s >= self._last_nonzero_safe_command_s >= self._last_nonzero_command_s:
                self._last_nonzero_command_s = now_s
        else:
            self._last_nonzero_command_s = 0.0
            self._last_nonzero_safe_command_s = 0.0
        self._publish_state(reason, linear_mps, angular_radps, clearance)
        if self.state.mode in {"done", "fault"}:
            if self.state.mode == "fault" and not self._fault_estop_sent:
                self.estop_pub.publish(Bool(data=True))
                self._fault_estop_sent = True
            self.enabled = False
            if bool(self.get_parameter("shutdown_on_terminal_state").value):
                self.get_logger().info(f"coverage sweep reached terminal state={self.state.mode}; shutting down launch")
                self._terminal_shutdown_requested = True

    def _save_home_pose(self, pose: SweepPose) -> None:
        payload = {
            "frame_id": "odom",
            "home": asdict(pose),
            "saved_monotonic_s": monotonic(),
            "source": "visual_slam/tracking/odometry",
        }
        (self.output_dir / "home_pose.json").write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
        self.get_logger().info(f"saved coverage sweep home pose: {payload}")

    def _publish_zero(self, reason: str) -> None:
        self.cmd_pub.publish(Twist())
        self._last_nonzero_command_s = 0.0
        self._last_nonzero_safe_command_s = 0.0
        self._publish_state(reason, 0.0, 0.0, None)

    def _motion_pipeline_fault(self, now_s: float) -> str:
        if self._last_nonzero_command_s <= 0.0:
            return ""
        filter_grace_s = float(self.get_parameter("safety_filter_grace_s").value)
        if self._last_nonzero_safe_command_s < self._last_nonzero_command_s:
            if now_s - self._last_nonzero_command_s > filter_grace_s:
                return "safety filter did not pass nonzero motion command"
            return ""
        ack_grace_s = float(self.get_parameter("drive_ack_grace_s").value)
        if not bool(self.get_parameter("require_drive_ack").value):
            return ""
        if now_s - self._last_nonzero_safe_command_s > ack_grace_s and self._last_drive_ack_s < self._last_nonzero_safe_command_s:
            return "drive bridge did not acknowledge nonzero safe command"
        return ""

    def _clearance_with_safety_gate_block(self, clearance: SectorClearance) -> SectorClearance:
        safety = self._last_safety_payload
        if not isinstance(safety, dict):
            return clearance
        safety_state = str(safety.get("state") or "")
        latched_front_blocked = bool(safety.get("latched_front_depth_blocked", False))
        raw_linear = float(safety.get("raw_linear_x") or 0.0)
        filtered_linear = float(safety.get("linear_x") or 0.0)
        forward_was_blocked = raw_linear > 0.0 and filtered_linear == 0.0
        if safety_state != "directional_depth_blocked" and not (latched_front_blocked and forward_was_blocked):
            return clearance

        safety_ranges = [
            safety.get("front_depth_min_m"),
            safety.get("corridor_depth_min_m"),
            clearance.front_m,
            clearance.observed_min_m,
        ]
        finite_ranges = [
            float(value)
            for value in safety_ranges
            if isinstance(value, (int, float)) and math.isfinite(float(value))
        ]
        blocked_range = min(finite_ranges) if finite_ranges else max(0.01, self.config.min_front_clearance_m - 0.01)
        return SectorClearance(
            front_m=blocked_range,
            left_m=clearance.left_m,
            right_m=clearance.right_m,
            observed_min_m=min(clearance.observed_min_m, blocked_range)
            if clearance.observed_min_m is not None
            else blocked_range,
            front_bin_count=max(clearance.front_bin_count, self.config.min_front_obstacle_bins),
            left_bin_count=clearance.left_bin_count,
            right_bin_count=clearance.right_bin_count,
            observed_bin_count=max(clearance.observed_bin_count, self.config.min_front_obstacle_bins),
            front_blocked_bin_count=max(clearance.front_blocked_bin_count, self.config.min_front_obstacle_bins),
            turn_blocked_bin_count=clearance.turn_blocked_bin_count,
        )

    def _is_executable_motion(self, linear_mps: float, angular_radps: float) -> bool:
        return is_executable_motion(
            linear_mps,
            angular_radps,
            linear_deadband_mps=float(self.get_parameter("executable_linear_deadband_mps").value),
            angular_deadband_radps=float(self.get_parameter("executable_angular_deadband_radps").value),
        )

    def _publish_state(self, reason: str, linear_mps: float, angular_radps: float, clearance: object | None) -> None:
        payload = {
            "reason": reason,
            "linear_mps": linear_mps,
            "angular_radps": angular_radps,
            "state": asdict(self.state),
            "clearance": asdict(clearance) if clearance is not None else None,
            "depth_health": self._depth_health_payload,
            "drive_ack": {
                "last_nonzero_command_s": self._last_nonzero_command_s,
                "last_nonzero_safe_command_s": self._last_nonzero_safe_command_s,
                "last_drive_ack_s": self._last_drive_ack_s,
                "last_drive_ack": self._last_drive_ack_payload,
            },
            "safety_gate": self._last_safety_payload,
        }
        data = json.dumps(payload, sort_keys=True)
        self.state_pub.publish(String(data=data))
        self._state_log.write(data + "\n")
        self._state_log.flush()

    def destroy_node(self) -> bool:
        try:
            self._state_log.close()
        finally:
            return super().destroy_node()


def _pose_from_odom(msg: Odometry) -> SweepPose:
    pose = msg.pose.pose
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return SweepPose(float(pose.position.x), float(pose.position.y), yaw)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CoverageSweepNode()
    try:
        while rclpy.ok() and not node._terminal_shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
