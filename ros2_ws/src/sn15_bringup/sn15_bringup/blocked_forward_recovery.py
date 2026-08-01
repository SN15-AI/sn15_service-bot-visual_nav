from __future__ import annotations

import json
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from sn15_bringup.blocked_forward_recovery_core import (
    BlockedForwardRecoveryConfig,
    RecoveryDecision,
    choose_turn_direction,
    recovery_decision,
    safety_state_blocks_forward,
)


class BlockedForwardRecovery(Node):
    def __init__(self) -> None:
        super().__init__("sn15_blocked_forward_recovery")
        self.declare_parameter("forward_trigger_mps", 0.015)
        self.declare_parameter("blocked_trigger_duration_s", 5.0)
        self.declare_parameter("backup_distance_m", 0.05)
        self.declare_parameter("backup_speed_mps", 0.055)
        self.declare_parameter("angular_speed_radps", 0.18)
        self.declare_parameter("command_duration_s", 0.8)
        self.declare_parameter("cooldown_s", 5.0)
        self.declare_parameter("clear_cancel_duration_s", 0.25)
        self.declare_parameter("source_timeout_s", 0.6)
        self.declare_parameter("publish_period_s", 0.05)
        self.config = self._config_from_parameters()
        self.config.validate()
        self._last_config_error = ""
        self._last_config_error_log_s = 0.0
        self._last_parameter_snapshot = self._parameter_snapshot()
        self._last_publish_period_s = float(self.get_parameter("publish_period_s").value)

        self._last_nav_cmd: Twist | None = None
        self._last_nav_s: float | None = None
        self._last_blocked_cmd: Twist | None = None
        self._last_blocked_s: float | None = None
        self._safety_blocked = False
        self._scan_ranges: tuple[float, ...] | None = None
        self._scan_angle_min = 0.0
        self._scan_angle_increment = 0.0
        self._scan_range_min = 0.0
        self._scan_range_max = 0.0
        self._recovery_started_s = 0.0
        self._recovery_active_until_s = 0.0
        self._last_recovery_end_s = -999.0
        self._recovery_clear_since_s: float | None = None
        self._blocked_since_s: float | None = None
        self._turn_direction = 1
        self._last_reason = ""
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel_out", 10)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(Twist, "nav_cmd_vel", self._on_nav_cmd, 10)
        self.create_subscription(Twist, "blocked_cmd_vel", self._on_blocked_cmd, 10)
        self.create_subscription(String, "safety_state", self._on_safety_state, 10)
        self.create_subscription(LaserScan, "obstacle_scan", self._on_scan, qos_profile_sensor_data)
        self._timer = self.create_timer(self._last_publish_period_s, self._publish)
        self.get_logger().info("SN15 blocked-forward recovery ready")

    def _config_from_parameters(self) -> BlockedForwardRecoveryConfig:
        return BlockedForwardRecoveryConfig(
            forward_trigger_mps=float(self.get_parameter("forward_trigger_mps").value),
            blocked_trigger_duration_s=float(self.get_parameter("blocked_trigger_duration_s").value),
            backup_distance_m=float(self.get_parameter("backup_distance_m").value),
            backup_speed_mps=float(self.get_parameter("backup_speed_mps").value),
            angular_speed_radps=float(self.get_parameter("angular_speed_radps").value),
            command_duration_s=float(self.get_parameter("command_duration_s").value),
            cooldown_s=float(self.get_parameter("cooldown_s").value),
            clear_cancel_duration_s=float(self.get_parameter("clear_cancel_duration_s").value),
            source_timeout_s=float(self.get_parameter("source_timeout_s").value),
        )

    def _parameter_snapshot(self) -> tuple[float, ...]:
        return (
            float(self.get_parameter("forward_trigger_mps").value),
            float(self.get_parameter("blocked_trigger_duration_s").value),
            float(self.get_parameter("backup_distance_m").value),
            float(self.get_parameter("backup_speed_mps").value),
            float(self.get_parameter("angular_speed_radps").value),
            float(self.get_parameter("command_duration_s").value),
            float(self.get_parameter("cooldown_s").value),
            float(self.get_parameter("clear_cancel_duration_s").value),
            float(self.get_parameter("source_timeout_s").value),
            float(self.get_parameter("publish_period_s").value),
        )

    def _refresh_config(self) -> None:
        snapshot = self._parameter_snapshot()
        if snapshot == self._last_parameter_snapshot:
            return
        previous = self.config
        try:
            updated = self._config_from_parameters()
            updated.validate()
        except ValueError as exc:
            now_s = monotonic()
            self.config = previous
            self._last_parameter_snapshot = snapshot
            self._last_config_error = str(exc)
            if now_s - self._last_config_error_log_s >= 2.0:
                self._last_config_error_log_s = now_s
                self.get_logger().error(f"ignored invalid blocked-forward recovery parameters: {exc}")
            return
        self.config = updated
        self._last_parameter_snapshot = snapshot
        self._last_config_error = ""
        publish_period_s = snapshot[-1]
        if publish_period_s != self._last_publish_period_s:
            self._last_publish_period_s = publish_period_s
            self._timer.cancel()
            self._timer = self.create_timer(publish_period_s, self._publish)
        self._publish_state(
            RecoveryDecision(False, 0.0, 0.0, "parameters_updated"),
            blocked_duration_s=0.0,
            blocked_linear=None,
            force=True,
        )

    def _on_nav_cmd(self, msg: Twist) -> None:
        self._last_nav_cmd = msg
        self._last_nav_s = monotonic()

    def _on_blocked_cmd(self, msg: Twist) -> None:
        self._last_blocked_cmd = msg
        self._last_blocked_s = monotonic()

    def _on_safety_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._safety_blocked = False
            return
        self._safety_blocked = safety_state_blocks_forward(payload)

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_ranges = tuple(float(value) for value in msg.ranges)
        self._scan_angle_min = float(msg.angle_min)
        self._scan_angle_increment = float(msg.angle_increment)
        self._scan_range_min = float(msg.range_min)
        self._scan_range_max = float(msg.range_max)

    def _publish(self) -> None:
        self._refresh_config()
        now_s = monotonic()
        if self._recovery_active_until_s > 0.0 and now_s > self._recovery_active_until_s:
            self._last_recovery_end_s = self._recovery_active_until_s
            self._recovery_started_s = 0.0
            self._recovery_active_until_s = 0.0
            self._recovery_clear_since_s = None
            self._blocked_since_s = None
        nav_age_s = 999.0 if self._last_nav_s is None else now_s - self._last_nav_s
        nav_linear = 0.0 if self._last_nav_cmd is None else float(self._last_nav_cmd.linear.x)
        blocked_age_s = 999.0 if self._last_blocked_s is None else now_s - self._last_blocked_s
        blocked_linear = None
        if self._last_blocked_cmd is not None and blocked_age_s <= self.config.source_timeout_s:
            blocked_linear = float(self._last_blocked_cmd.linear.x)
        nav_forward = nav_age_s <= self.config.source_timeout_s and nav_linear >= self.config.forward_trigger_mps
        output_blocked = blocked_linear is not None and abs(blocked_linear) < self.config.forward_trigger_mps
        blocked_now = nav_forward and (self._safety_blocked or output_blocked)
        if self._recovery_active_until_s > 0.0:
            if blocked_now:
                self._recovery_clear_since_s = None
            elif self._recovery_clear_since_s is None:
                self._recovery_clear_since_s = now_s
            elif now_s - self._recovery_clear_since_s >= self.config.clear_cancel_duration_s:
                self._last_recovery_end_s = now_s - self.config.cooldown_s
                self._recovery_started_s = 0.0
                self._recovery_active_until_s = 0.0
                self._recovery_clear_since_s = None
                self._blocked_since_s = None
                msg = Twist()
                self._cmd_pub.publish(msg)
                self._publish_state(
                    RecoveryDecision(False, 0.0, 0.0, "cleared_during_recovery"),
                    blocked_duration_s=0.0,
                    blocked_linear=blocked_linear,
                )
                return
        if blocked_now:
            if self._blocked_since_s is None:
                self._blocked_since_s = now_s
        else:
            self._blocked_since_s = None
        blocked_duration_s = 0.0 if self._blocked_since_s is None else now_s - self._blocked_since_s
        if self._scan_ranges is not None:
            self._turn_direction = choose_turn_direction(
                self._scan_ranges,
                angle_min=self._scan_angle_min,
                angle_increment=self._scan_angle_increment,
                range_min=self._scan_range_min,
                range_max=self._scan_range_max,
                config=self.config,
            )
        decision = recovery_decision(
            nav_linear_x_mps=nav_linear,
            nav_age_s=nav_age_s,
            safety_blocked=self._safety_blocked,
            recovery_started_s=self._recovery_started_s,
            recovery_active_until_s=self._recovery_active_until_s,
            last_recovery_end_s=self._last_recovery_end_s,
            now_s=now_s,
            turn_direction=self._turn_direction,
            config=self.config,
            blocked_output_linear_x_mps=blocked_linear,
            blocked_duration_s=blocked_duration_s,
        )
        if decision.reason == "triggered":
            self._recovery_started_s = now_s
            self._recovery_active_until_s = now_s + self.config.recovery_duration_s
        msg = Twist()
        msg.linear.x = decision.linear_x_mps
        msg.angular.z = decision.angular_z_radps
        self._cmd_pub.publish(msg)
        self._publish_state(decision, blocked_duration_s=blocked_duration_s, blocked_linear=blocked_linear)

    def _publish_state(
        self,
        decision: RecoveryDecision,
        *,
        blocked_duration_s: float,
        blocked_linear: float | None,
        force: bool = False,
    ) -> None:
        if force or decision.reason != self._last_reason:
            self._last_reason = decision.reason
            self._state_pub.publish(
                String(
                    data=json.dumps(
                        {
                            "active": decision.active,
                            "backup_distance_m": self.config.backup_distance_m,
                            "backup_duration_s": self.config.backup_duration_s,
                            "backup_speed_mps": self.config.backup_speed_mps,
                            "turn_duration_s": self.config.command_duration_s,
                            "turn_speed_radps": self.config.angular_speed_radps,
                            "recovery_duration_s": self.config.recovery_duration_s,
                            "clear_cancel_duration_s": self.config.clear_cancel_duration_s,
                            "blocked_duration_s": blocked_duration_s,
                            "blocked_trigger_duration_s": self.config.blocked_trigger_duration_s,
                            "angular_z_radps": decision.angular_z_radps,
                            "linear_x_mps": decision.linear_x_mps,
                            "reason": decision.reason,
                            "last_config_error": self._last_config_error,
                            "blocked_output_linear_x_mps": blocked_linear,
                            "safety_blocked": self._safety_blocked,
                            "turn_direction": self._turn_direction,
                        },
                        sort_keys=True,
                    )
                )
            )


def main() -> None:
    rclpy.init()
    node = BlockedForwardRecovery()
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
