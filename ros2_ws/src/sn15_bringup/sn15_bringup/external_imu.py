from __future__ import annotations

from dataclasses import asdict
import json
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from sn15_bringup.external_imu_core import ExternalImuSample, WitImuParser


class ExternalImuNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_external_imu")
        self._declare_parameters()
        self._serial = None
        self._parser = WitImuParser()
        self._last_open_attempt_s = 0.0
        self._last_sample_s: float | None = None
        self._bytes_received = 0
        self._samples_published = 0
        self._last_error = ""
        self._imu_pub = self.create_publisher(Imu, "data", qos_profile_sensor_data)
        self._state_pub = self.create_publisher(String, "state", 10)
        self._read_timer = self.create_timer(float(self.get_parameter("poll_period_s").value), self._on_read_timer)
        self._state_timer = self.create_timer(float(self.get_parameter("state_publish_period_s").value), self._publish_state)
        self.get_logger().info(
            "SN15 external IMU bridge starting on "
            f"{self.get_parameter('port').value} baud={self.get_parameter('baudrate').value}"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("port", "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("frame_id", "external_imu_link")
        self.declare_parameter("poll_period_s", 0.005)
        self.declare_parameter("read_timeout_s", 0.02)
        self.declare_parameter("reconnect_period_s", 1.0)
        self.declare_parameter("state_publish_period_s", 1.0)
        self.declare_parameter("linear_acceleration_covariance", 0.04)
        self.declare_parameter("angular_velocity_covariance", 0.01)
        self.declare_parameter("orientation_covariance", 0.05)

    def _on_read_timer(self) -> None:
        serial_port = self._ensure_serial()
        if serial_port is None:
            return
        try:
            waiting = int(getattr(serial_port, "in_waiting", 0))
            data = serial_port.read(max(1, min(waiting, 256)))
        except Exception as exc:
            self._last_error = str(exc)
            self.get_logger().warning(f"external IMU read failed: {exc}")
            self._close_serial()
            return
        if not data:
            return
        self._bytes_received += len(data)
        for sample in self._parser.feed(data):
            self._publish_sample(sample)

    def _ensure_serial(self):
        if self._serial is not None:
            return self._serial
        now_s = monotonic()
        reconnect_period_s = float(self.get_parameter("reconnect_period_s").value)
        if now_s - self._last_open_attempt_s < reconnect_period_s:
            return None
        self._last_open_attempt_s = now_s
        try:
            import serial

            self._serial = serial.Serial(
                str(self.get_parameter("port").value),
                baudrate=int(self.get_parameter("baudrate").value),
                timeout=float(self.get_parameter("read_timeout_s").value),
            )
            self._serial.reset_input_buffer()
            self._last_error = ""
            self.get_logger().info("external IMU serial port opened")
        except Exception as exc:
            self._last_error = str(exc)
            self.get_logger().warning(f"external IMU serial open failed: {exc}")
            self._serial = None
        return self._serial

    def _publish_sample(self, sample: ExternalImuSample) -> None:
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter("frame_id").value)
        if sample.orientation_xyzw is None:
            msg.orientation_covariance[0] = -1.0
        else:
            msg.orientation.x = sample.orientation_xyzw[0]
            msg.orientation.y = sample.orientation_xyzw[1]
            msg.orientation.z = sample.orientation_xyzw[2]
            msg.orientation.w = sample.orientation_xyzw[3]
            _set_diagonal(msg.orientation_covariance, float(self.get_parameter("orientation_covariance").value))
        msg.angular_velocity.x = sample.angular_velocity_radps[0]
        msg.angular_velocity.y = sample.angular_velocity_radps[1]
        msg.angular_velocity.z = sample.angular_velocity_radps[2]
        _set_diagonal(msg.angular_velocity_covariance, float(self.get_parameter("angular_velocity_covariance").value))
        msg.linear_acceleration.x = sample.linear_acceleration_mps2[0]
        msg.linear_acceleration.y = sample.linear_acceleration_mps2[1]
        msg.linear_acceleration.z = sample.linear_acceleration_mps2[2]
        _set_diagonal(
            msg.linear_acceleration_covariance,
            float(self.get_parameter("linear_acceleration_covariance").value),
        )
        self._imu_pub.publish(msg)
        self._last_sample_s = monotonic()
        self._samples_published += 1

    def _publish_state(self) -> None:
        now_s = monotonic()
        payload = {
            "connected": self._serial is not None,
            "port": str(self.get_parameter("port").value),
            "baudrate": int(self.get_parameter("baudrate").value),
            "frame_id": str(self.get_parameter("frame_id").value),
            "bytes_received": self._bytes_received,
            "samples_published": self._samples_published,
            "last_sample_age_s": None if self._last_sample_s is None else max(0.0, now_s - self._last_sample_s),
            "last_error": self._last_error,
            "parser": asdict(self._parser.stats),
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _close_serial(self) -> None:
        if self._serial is None:
            return
        try:
            self._serial.close()
        except Exception:
            pass
        self._serial = None

    def destroy_node(self) -> bool:
        self._close_serial()
        return super().destroy_node()


def _set_diagonal(covariance, value: float) -> None:
    covariance[0] = value
    covariance[4] = value
    covariance[8] = value


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ExternalImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
