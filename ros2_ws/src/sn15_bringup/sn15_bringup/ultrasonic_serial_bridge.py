from __future__ import annotations

import json
from threading import Thread
from time import monotonic, sleep
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import String

from sn15_bringup.ultrasonic_serial_bridge_core import (
    UltrasonicSerialConfig,
    clamp_range_for_message,
    matches_stuck_all_sensors_default,
    parse_ultrasonic_csv_line,
)

try:
    import serial
except ImportError:  # pragma: no cover - handled at runtime on robot
    serial = None


class UltrasonicSerialBridge(Node):
    def __init__(self) -> None:
        super().__init__("sn15_ultrasonic_serial_bridge")
        self.declare_parameter(
            "port",
            "/dev/serial/by-id/usb-Waveshare_RP2040_Zero_E6635C469F6E1628-if00",
        )
        self.declare_parameter("baud", 115200)
        self.declare_parameter("read_timeout_s", 0.2)
        self.declare_parameter("reconnect_delay_s", 1.0)
        self.declare_parameter("min_range_m", 0.03)
        self.declare_parameter("max_range_m", 4.0)
        self.declare_parameter("field_of_view_rad", 0.52)
        self.declare_parameter("frame_prefix", "sn15_ultrasonic_")
        self.declare_parameter("sensor_names", list(UltrasonicSerialConfig().sensor_names))
        self.declare_parameter("stuck_all_sensors_range_m", 0.0)
        self.declare_parameter("stuck_all_sensors_tolerance_m", 0.005)
        self.declare_parameter("stuck_all_sensors_required_count", 1)
        self.declare_parameter("state_publish_period_s", 1.0)
        self.config = UltrasonicSerialConfig(
            sensor_names=tuple(str(name) for name in self.get_parameter("sensor_names").value),
            min_range_m=float(self.get_parameter("min_range_m").value),
            max_range_m=float(self.get_parameter("max_range_m").value),
            field_of_view_rad=float(self.get_parameter("field_of_view_rad").value),
        )
        self.config.validate()
        self._range_pubs = {
            name: self.create_publisher(Range, f"/sn15/ultrasonic/{name}", 10)
            for name in self.config.sensor_names
        }
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._running = True
        self._lines_received = 0
        self._valid_samples = 0
        self._invalid_lines = 0
        self._last_invalid_line = ""
        self._last_valid_wall_s: float | None = None
        self._last_error = ""
        self._last_state_publish_s = 0.0
        self._stuck_pattern_count = 0
        self._stuck_replaced_samples = 0
        self._thread = Thread(target=self._serial_loop, name="sn15_ultrasonic_serial", daemon=True)
        self._thread.start()
        self.create_timer(float(self.get_parameter("state_publish_period_s").value), self._publish_state)
        self.get_logger().info(
            f"SN15 ultrasonic serial bridge reading {self.get_parameter('port').value} "
            f"at {self.get_parameter('baud').value} baud for {self.config.sensor_names}"
        )

    def destroy_node(self) -> bool:
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        return super().destroy_node()

    def _serial_loop(self) -> None:
        if serial is None:
            self._last_error = "pyserial is not installed"
            self.get_logger().error(self._last_error)
            return
        port = str(self.get_parameter("port").value)
        baud = int(self.get_parameter("baud").value)
        timeout_s = float(self.get_parameter("read_timeout_s").value)
        reconnect_delay_s = float(self.get_parameter("reconnect_delay_s").value)
        while self._running:
            try:
                with serial.Serial(port=port, baudrate=baud, timeout=timeout_s) as handle:
                    self._last_error = ""
                    while self._running:
                        raw = handle.readline()
                        if not raw:
                            continue
                        self._handle_line(raw.decode("utf-8", "replace"))
            except Exception as exc:
                self._last_error = str(exc)
                self.get_logger().warn(f"ultrasonic serial read failed: {exc}")
                sleep(reconnect_delay_s)

    def _handle_line(self, line: str) -> None:
        self._lines_received += 1
        values = parse_ultrasonic_csv_line(line, config=self.config)
        if values is None:
            self._invalid_lines += 1
            self._last_invalid_line = line.strip()[:160]
            return
        values = self._replace_stuck_default_values(values)
        self._valid_samples += 1
        self._last_valid_wall_s = monotonic()
        stamp = self.get_clock().now().to_msg()
        for name, value_m in zip(self.config.sensor_names, values, strict=True):
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f"{self.get_parameter('frame_prefix').value}{name}"
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = self.config.field_of_view_rad
            msg.min_range = self.config.min_range_m
            msg.max_range = self.config.max_range_m
            msg.range = clamp_range_for_message(value_m, config=self.config)
            self._range_pubs[name].publish(msg)

    def _replace_stuck_default_values(self, values: tuple[float, ...]) -> tuple[float, ...]:
        target_m = float(self.get_parameter("stuck_all_sensors_range_m").value)
        if target_m <= 0.0 or len(values) < 2:
            self._stuck_pattern_count = 0
            return values

        tolerance_m = max(0.0, float(self.get_parameter("stuck_all_sensors_tolerance_m").value))
        required_count = max(1, int(self.get_parameter("stuck_all_sensors_required_count").value))
        if matches_stuck_all_sensors_default(values, target_m=target_m, tolerance_m=tolerance_m):
            self._stuck_pattern_count += 1
        else:
            self._stuck_pattern_count = 0
            return values

        if self._stuck_pattern_count < required_count:
            return values

        self._stuck_replaced_samples += 1
        return tuple(self.config.max_range_m for _ in values)

    def _publish_state(self) -> None:
        now_s = monotonic()
        age_s = None if self._last_valid_wall_s is None else now_s - self._last_valid_wall_s
        payload: dict[str, Any] = {
            "port": str(self.get_parameter("port").value),
            "baud": int(self.get_parameter("baud").value),
            "lines_received": self._lines_received,
            "valid_samples": self._valid_samples,
            "invalid_lines": self._invalid_lines,
            "last_invalid_line": self._last_invalid_line,
            "sensor_names": list(self.config.sensor_names),
            "last_valid_age_s": age_s,
            "last_error": self._last_error,
            "stuck_all_sensors_range_m": float(self.get_parameter("stuck_all_sensors_range_m").value),
            "stuck_pattern_count": self._stuck_pattern_count,
            "stuck_replaced_samples": self._stuck_replaced_samples,
            "ready": age_s is not None and age_s <= 1.0 and not self._last_error,
        }
        self._last_state_publish_s = now_s
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = UltrasonicSerialBridge()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
