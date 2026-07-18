from __future__ import annotations

import json
import math
from pathlib import Path
from time import monotonic, time
from typing import Any

from geometry_msgs.msg import Twist
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String


class ObstacleStopLogger(Node):
    def __init__(self) -> None:
        super().__init__("sn15_obstacle_stop_logger")
        self.declare_parameter("log_path", "data/runs/obstacle_stop_test/latest.jsonl")
        self.declare_parameter("publish_period_s", 0.25)
        self.declare_parameter("rplidar_stop_distance_m", 0.40)
        self.declare_parameter("rplidar_x_m", 0.34)
        self.declare_parameter("rplidar_yaw_rad", 3.19)
        self.declare_parameter("rplidar_front_start_x_m", 0.28)
        self.declare_parameter("rplidar_front_half_width_m", 0.34)
        self.declare_parameter("ultrasonic_front_stop_distance_m", 0.40)
        self.declare_parameter("ultrasonic_rear_stop_distance_m", 0.20)
        self.declare_parameter(
            "ultrasonic_sensor_names",
            ["front_left", "front_center", "front_right", "left", "back_left", "middle_back", "back_right", "right"],
        )
        self.declare_parameter("ultrasonic_stale_timeout_s", 0.75)
        self._last_scan: dict[str, Any] = {}
        self._ultrasonic: dict[str, tuple[float, float]] = {}
        self._cmd_in = Twist()
        self._collision_cmd = Twist()
        self._safe_cmd = Twist()
        self._collision_state: Any = None
        self._safety_state: Any = None
        self._last_publish_s = 0.0

        path = Path(str(self.get_parameter("log_path").value)).expanduser()
        if not path.is_absolute():
            path = Path.cwd() / path
        path.parent.mkdir(parents=True, exist_ok=True)
        self._log_path = path

        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        for sensor_name in tuple(str(name) for name in self.get_parameter("ultrasonic_sensor_names").value):
            self.create_subscription(
                Range,
                f"/sn15/ultrasonic/{sensor_name}",
                lambda msg, name=sensor_name: self._on_ultrasonic(name, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(Twist, "/cmd_vel_smoothed", lambda msg: setattr(self, "_cmd_in", msg), 20)
        self.create_subscription(Twist, "/sn15/collision_cmd_vel", lambda msg: setattr(self, "_collision_cmd", msg), 20)
        self.create_subscription(Twist, "/sn15/safe_cmd_vel", lambda msg: setattr(self, "_safe_cmd", msg), 20)
        self.create_subscription(CollisionMonitorState, "/sn15/collision_monitor/state", lambda msg: setattr(self, "_collision_state", _collision_state_row(msg)), 20)
        self.create_subscription(String, "/sn15_safety_gate/state", lambda msg: setattr(self, "_safety_state", _json_or_text(msg.data)), 20)
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._on_timer)
        self.get_logger().info(f"SN15 obstacle stop logger writing {self._log_path}")

    def _on_scan(self, msg: LaserScan) -> None:
        laser_x_m = float(self.get_parameter("rplidar_x_m").value)
        laser_yaw_rad = float(self.get_parameter("rplidar_yaw_rad").value)
        front_start_x_m = float(self.get_parameter("rplidar_front_start_x_m").value)
        front_half_width_m = float(self.get_parameter("rplidar_front_half_width_m").value)
        front_ranges: list[float] = []
        all_ranges: list[float] = []
        for index, raw_value in enumerate(msg.ranges):
            value = float(raw_value)
            if not math.isfinite(value) or value < msg.range_min or value > msg.range_max:
                continue
            all_ranges.append(value)
            angle = float(msg.angle_min) + index * float(msg.angle_increment)
            base_angle = angle + laser_yaw_rad
            point_x_m = laser_x_m + value * math.cos(base_angle)
            point_y_m = value * math.sin(base_angle)
            if point_x_m >= front_start_x_m and abs(point_y_m) <= front_half_width_m:
                front_ranges.append(value)
        self._last_scan = {
            "stamp_s": monotonic(),
            "frame_id": msg.header.frame_id,
            "nearest_m": min(all_ranges) if all_ranges else None,
            "nearest_front_m": min(front_ranges) if front_ranges else None,
            "front_sample_count": len(front_ranges),
            "sample_count": len(all_ranges),
        }

    def _on_ultrasonic(self, name: str, msg: Range) -> None:
        self._ultrasonic[name] = (float(msg.range), monotonic())

    def _on_timer(self) -> None:
        now_s = monotonic()
        if now_s - self._last_publish_s < float(self.get_parameter("publish_period_s").value):
            return
        self._last_publish_s = now_s
        row = self._snapshot(now_s)
        self._write(row)
        rp = _fmt_m(row["rplidar"].get("nearest_front_m"))
        rp_any = _fmt_m(row["rplidar"].get("nearest_m"))
        front_us = _fmt_m(row["ultrasonic"]["nearest_front_m"])
        rear_us = _fmt_m(row["ultrasonic"]["nearest_rear_m"])
        self.get_logger().info(
            "obstacle_stop_test "
            f"rp_near={rp} rp_any={rp_any} rp_stop={row['rplidar']['stop_required']} "
            f"front_us={front_us} front_stop={row['ultrasonic']['front_stop_required']} "
            f"rear_us={rear_us} rear_stop={row['ultrasonic']['rear_stop_required']} "
            f"static_stop={row['stop']['required_static']} "
            f"cmd_in={row['cmd']['in_linear_x_mps']:.3f} "
            f"collision_out={row['cmd']['collision_linear_x_mps']:.3f} "
            f"safe={row['cmd']['safe_linear_x_mps']:.3f} "
            f"command_stopped={row['stop']['stopped_forward']}"
        )

    def _snapshot(self, now_s: float) -> dict[str, Any]:
        rp_stop_m = float(self.get_parameter("rplidar_stop_distance_m").value)
        front_us_stop_m = float(self.get_parameter("ultrasonic_front_stop_distance_m").value)
        rear_us_stop_m = float(self.get_parameter("ultrasonic_rear_stop_distance_m").value)
        stale_timeout_s = float(self.get_parameter("ultrasonic_stale_timeout_s").value)
        front_values: list[float] = []
        rear_values: list[float] = []
        stale: list[str] = []
        expected_sensor_names = tuple(str(name) for name in self.get_parameter("ultrasonic_sensor_names").value)
        for name in expected_sensor_names:
            sample = self._ultrasonic.get(name)
            if sample is None:
                stale.append(name)
                continue
            value, received_s = sample
            if now_s - received_s > stale_timeout_s:
                stale.append(name)
                continue
            if not math.isfinite(value):
                continue
            if "front" in name:
                front_values.append(value)
            elif _is_rear_or_side_ultrasonic(name):
                rear_values.append(value)
        rp_front = self._last_scan.get("nearest_front_m")
        rp_stop_required = rp_front is not None and float(rp_front) <= rp_stop_m
        front_us_stop_required = bool(front_values) and min(front_values) <= front_us_stop_m
        rear_us_stop_required = bool(rear_values) and min(rear_values) <= rear_us_stop_m
        input_forward = float(self._cmd_in.linear.x) > 0.015
        stopped_forward = input_forward and abs(float(self._collision_cmd.linear.x)) <= 0.005 and abs(float(self._safe_cmd.linear.x)) <= 0.005
        return {
            "wall_time_s": time(),
            "ros_time_ns": self.get_clock().now().nanoseconds,
            "rplidar": {
                "stamp_s": self._last_scan.get("stamp_s"),
                "frame_id": self._last_scan.get("frame_id"),
                "nearest_m": self._last_scan.get("nearest_m"),
                "nearest_front_m": self._last_scan.get("nearest_front_m"),
                "front_sample_count": self._last_scan.get("front_sample_count", 0),
                "sample_count": self._last_scan.get("sample_count", 0),
                "stop_distance_m": rp_stop_m,
                "stop_required": rp_stop_required,
            },
            "ultrasonic": {
                "nearest_front_m": min(front_values) if front_values else None,
                "front_stop_distance_m": front_us_stop_m,
                "front_stop_required": front_us_stop_required,
                "nearest_rear_m": min(rear_values) if rear_values else None,
                "rear_stop_distance_m": rear_us_stop_m,
                "rear_stop_required": rear_us_stop_required,
                "stale_sensors": sorted(stale),
            },
            "cmd": {
                "in_linear_x_mps": float(self._cmd_in.linear.x),
                "collision_linear_x_mps": float(self._collision_cmd.linear.x),
                "safe_linear_x_mps": float(self._safe_cmd.linear.x),
            },
            "stop": {
                "required_static": rp_stop_required or front_us_stop_required or rear_us_stop_required,
                "stopped_forward": stopped_forward,
            },
            "collision_monitor_state": self._collision_state,
            "safety_gate_state": self._safety_state,
        }

    def _write(self, row: dict[str, Any]) -> None:
        with self._log_path.open("a", encoding="utf-8") as file:
            file.write(json.dumps(row, sort_keys=True) + "\n")


def _json_or_text(data: str) -> Any:
    try:
        return json.loads(data)
    except json.JSONDecodeError:
        return data


def _collision_state_row(msg: CollisionMonitorState) -> dict[str, Any]:
    return {
        "action_type": int(msg.action_type),
        "action": _collision_action_name(int(msg.action_type)),
        "polygon_name": str(msg.polygon_name),
    }


def _collision_action_name(action_type: int) -> str:
    return {
        int(CollisionMonitorState.DO_NOTHING): "DO_NOTHING",
        int(CollisionMonitorState.STOP): "STOP",
        int(CollisionMonitorState.SLOWDOWN): "SLOWDOWN",
        int(CollisionMonitorState.APPROACH): "APPROACH",
        int(CollisionMonitorState.LIMIT): "LIMIT",
    }.get(action_type, f"UNKNOWN_{action_type}")


def _is_rear_or_side_ultrasonic(name: str) -> bool:
    normalized = name.lower()
    return "back" in normalized or "rear" in normalized or normalized in {"left", "right"} or normalized.startswith("side")


def _fmt_m(value: object) -> str:
    if value is None:
        return "n/a"
    return f"{float(value):.2f}m"


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ObstacleStopLogger()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
