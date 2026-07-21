from __future__ import annotations

from dataclasses import asdict
import json
from math import cos, sin
import os
import sys
from time import monotonic

import rclpy
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from sn15_bringup.drive_bridge_core import DriveBridgeConfig, DriveBridgeRuntime, WheelOdometryIntegrator


class DriveBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_drive_bridge")
        self._declare_parameters()
        self.runtime = DriveBridgeRuntime(self._read_config())
        self.runtime.start()
        self._latest_cmd: tuple[float, float] = (0.0, 0.0)
        self._last_input_s = monotonic()
        self._last_sent_cmd: tuple[float, float] | None = None
        self._shutdown_requested = False
        self._wheel_odom = self._make_wheel_odom_integrator()
        self._tf_broadcaster = TransformBroadcaster(self)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.wheel_feedback_pub = self.create_publisher(String, "~/wheel_feedback", 10)
        self.wheel_odom_pub = self.create_publisher(Odometry, "wheel_odom", 20)
        self.cmd_sub = self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.unlock_wheels_srv = self.create_service(Trigger, "~/unlock_wheels", self._on_unlock_wheels)
        self.lock_wheels_srv = self.create_service(Trigger, "~/lock_wheels", self._on_lock_wheels)
        self.reset_wheel_odom_srv = self.create_service(Trigger, "~/reset_wheel_odom", self._on_reset_wheel_odom)
        self.command_timer = self.create_timer(float(self.get_parameter("command_period_s").value), self._on_command_timer)
        self.watchdog_timer = self.create_timer(float(self.get_parameter("watchdog_period_s").value), self._on_watchdog)
        self.wheel_feedback_timer = None
        if bool(self.get_parameter("enable_wheel_feedback").value):
            self.wheel_feedback_timer = self.create_timer(
                float(self.get_parameter("wheel_feedback_period_s").value),
                self._on_wheel_feedback_timer,
            )
        self.get_logger().info(f"SN15 drive bridge started with backend={self.runtime.backend_name}")

    def _declare_parameters(self) -> None:
        self.declare_parameter("real_drive", False)
        self.declare_parameter("arm_token", "")
        self.declare_parameter("drive_confirm", "")
        self.declare_parameter("max_linear_mps", 0.30)
        self.declare_parameter("max_angular_radps", 0.65)
        self.declare_parameter("linear_deadband_mps", 0.015)
        self.declare_parameter("angular_deadband_radps", 0.06)
        self.declare_parameter("command_timeout_s", 0.20)
        self.declare_parameter("watchdog_timeout_s", 0.35)
        self.declare_parameter("watchdog_period_s", 0.05)
        self.declare_parameter("command_period_s", 0.10)
        self.declare_parameter("exit_on_fault", True)
        self.declare_parameter("wheel_base_m", 0.46)
        self.declare_parameter("wheel_radius_m", 0.0508)
        self.declare_parameter("max_wheel_rpm", 120)
        self.declare_parameter("min_nonzero_wheel_rpm", 4)
        self.declare_parameter("motor_can_id", 0x601)
        self.declare_parameter("right_motor_inverted", True)
        self.declare_parameter("can_transport_backend", "python_can")
        self.declare_parameter("can_frame_repeats", 4)
        self.declare_parameter("can_device_index", 0)
        self.declare_parameter("can_channel", 0)
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("can_send_attempts", 3)
        self.declare_parameter("can_retry_delay_s", 0.005)
        self.declare_parameter("can_usb_timeout_ms", 1000)
        self.declare_parameter("can_startup_usb_timeout_ms", 1000)
        self.declare_parameter("can_batch_delay_s", 0.001)
        self.declare_parameter("can_open_settle_s", 0.05)
        self.declare_parameter("can_stop_channel_on_close", False)
        self.declare_parameter("require_motor_feedback_on_lock", False)
        self.declare_parameter("enable_wheel_feedback", False)
        self.declare_parameter("wheel_feedback_period_s", 0.10)
        self.declare_parameter("wheel_feedback_counts_per_revolution", 4096.0)
        self.declare_parameter("wheel_feedback_left_position_inverted", False)
        self.declare_parameter("wheel_feedback_right_position_inverted", True)
        self.declare_parameter("wheel_odom_frame", "wheel_odom")
        self.declare_parameter("wheel_odom_child_frame", "base_link")
        self.declare_parameter("publish_wheel_odom_tf", False)

    def _read_config(self) -> DriveBridgeConfig:
        return DriveBridgeConfig(
            real_drive=bool(self.get_parameter("real_drive").value),
            arm_token=str(self.get_parameter("arm_token").value),
            drive_confirm=str(self.get_parameter("drive_confirm").value),
            max_linear_mps=float(self.get_parameter("max_linear_mps").value),
            max_angular_radps=float(self.get_parameter("max_angular_radps").value),
            linear_deadband_mps=float(self.get_parameter("linear_deadband_mps").value),
            angular_deadband_radps=float(self.get_parameter("angular_deadband_radps").value),
            command_timeout_s=float(self.get_parameter("command_timeout_s").value),
            watchdog_timeout_s=float(self.get_parameter("watchdog_timeout_s").value),
            wheel_base_m=float(self.get_parameter("wheel_base_m").value),
            wheel_radius_m=float(self.get_parameter("wheel_radius_m").value),
            max_wheel_rpm=int(self.get_parameter("max_wheel_rpm").value),
            min_nonzero_wheel_rpm=int(self.get_parameter("min_nonzero_wheel_rpm").value),
            motor_can_id=int(self.get_parameter("motor_can_id").value),
            right_motor_inverted=bool(self.get_parameter("right_motor_inverted").value),
            can_transport_backend=str(self.get_parameter("can_transport_backend").value),
            can_frame_repeats=int(self.get_parameter("can_frame_repeats").value),
            can_device_index=int(self.get_parameter("can_device_index").value),
            can_channel=int(self.get_parameter("can_channel").value),
            can_bitrate=int(self.get_parameter("can_bitrate").value),
            can_send_attempts=int(self.get_parameter("can_send_attempts").value),
            can_retry_delay_s=float(self.get_parameter("can_retry_delay_s").value),
            can_usb_timeout_ms=int(self.get_parameter("can_usb_timeout_ms").value),
            can_startup_usb_timeout_ms=int(self.get_parameter("can_startup_usb_timeout_ms").value),
            can_batch_delay_s=float(self.get_parameter("can_batch_delay_s").value),
            can_open_settle_s=float(self.get_parameter("can_open_settle_s").value),
            can_stop_channel_on_close=bool(self.get_parameter("can_stop_channel_on_close").value),
            require_motor_feedback_on_lock=bool(self.get_parameter("require_motor_feedback_on_lock").value),
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._latest_cmd = (float(msg.linear.x), float(msg.angular.z))
        self._last_input_s = monotonic()

    def _on_command_timer(self) -> None:
        if self._shutdown_requested:
            return
        if self.runtime.wheels_unlocked:
            return
        elapsed_s = monotonic() - self._last_input_s
        if elapsed_s > float(self.get_parameter("command_timeout_s").value):
            command = (0.0, 0.0)
        else:
            command = self._latest_cmd
        if command == self._last_sent_cmd and command == (0.0, 0.0):
            return
        result = self.runtime.submit_twist(command[0], command[1])
        self._last_sent_cmd = command
        self._publish_result("cmd_vel", result)
        self._handle_result(result)

    def _on_watchdog(self) -> None:
        if self._shutdown_requested:
            return
        result = self.runtime.watchdog_tick()
        if not result.accepted:
            self._publish_result("watchdog", result)
            self._handle_result(result)

    def _on_wheel_feedback_timer(self) -> None:
        try:
            feedback = self.runtime.poll_wheel_feedback()
        except Exception as exc:
            self.get_logger().warning(f"wheel feedback poll failed: {exc}")
            return
        if feedback is None:
            self.wheel_feedback_pub.publish(String(data=json.dumps({"ready": False, "reason": "no wheel feedback"})))
            return
        now = self.get_clock().now()
        stamp_s = now.nanoseconds / 1_000_000_000.0
        sample = self._wheel_odom.update(feedback, stamp_s)
        payload = {
            "ready": True,
            "left_position_counts": feedback.left_position_counts,
            "right_position_counts": feedback.right_position_counts,
            "statusword": feedback.statusword,
        }
        if sample is not None:
            payload["odom"] = asdict(sample)
            self._publish_wheel_odom(sample, now.to_msg())
        self.wheel_feedback_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _publish_wheel_odom(self, sample, stamp) -> None:
        frame_id = str(self.get_parameter("wheel_odom_frame").value)
        child_frame_id = str(self.get_parameter("wheel_odom_child_frame").value)
        quat = _yaw_to_quaternion(sample.yaw_rad)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.child_frame_id = child_frame_id
        msg.pose.pose.position.x = sample.x_m
        msg.pose.pose.position.y = sample.y_m
        msg.pose.pose.orientation.x = quat[0]
        msg.pose.pose.orientation.y = quat[1]
        msg.pose.pose.orientation.z = quat[2]
        msg.pose.pose.orientation.w = quat[3]
        msg.twist.twist.linear.x = sample.linear_mps
        msg.twist.twist.angular.z = sample.angular_radps
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.10
        msg.twist.covariance[0] = 0.02
        msg.twist.covariance[35] = 0.05
        self.wheel_odom_pub.publish(msg)
        if bool(self.get_parameter("publish_wheel_odom_tf").value):
            transform = TransformStamped()
            transform.header = msg.header
            transform.child_frame_id = child_frame_id
            transform.transform.translation.x = sample.x_m
            transform.transform.translation.y = sample.y_m
            transform.transform.rotation.x = quat[0]
            transform.transform.rotation.y = quat[1]
            transform.transform.rotation.z = quat[2]
            transform.transform.rotation.w = quat[3]
            self._tf_broadcaster.sendTransform(transform)

    def _handle_result(self, result) -> None:
        if result.accepted:
            return
        if result.faulted:
            self.get_logger().error(result.reason)
            if bool(self.get_parameter("exit_on_fault").value):
                self._shutdown_requested = True
                self.get_logger().error("SN15 drive bridge exiting after fault so launch can fail closed")
                raise SystemExit(70)
        else:
            self.get_logger().warning(result.reason)

    def _on_unlock_wheels(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._latest_cmd = (0.0, 0.0)
        self._last_sent_cmd = None
        self._last_input_s = monotonic()
        result = self.runtime.unlock_wheels()
        self._publish_result("unlock_wheels", result)
        response.success = result.accepted
        response.message = result.reason
        self._handle_result(result)
        return response

    def _on_reset_wheel_odom(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._wheel_odom.reset()
        response.success = True
        response.message = "wheel odom reset; next wheel feedback sample will become the new odom origin"
        self.get_logger().info(response.message)
        return response

    def _on_lock_wheels(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._latest_cmd = (0.0, 0.0)
        self._last_sent_cmd = None
        self._last_input_s = monotonic()
        result = self.runtime.lock_wheels()
        self._publish_result("lock_wheels", result)
        response.success = result.accepted
        response.message = result.reason
        self._handle_result(result)
        return response

    def _publish_result(self, event: str, result) -> None:
        payload = {"event": event, "result": asdict(result)}
        self.state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _make_wheel_odom_integrator(self) -> WheelOdometryIntegrator:
        return WheelOdometryIntegrator(
            counts_per_revolution=float(self.get_parameter("wheel_feedback_counts_per_revolution").value),
            wheel_radius_m=float(self.get_parameter("wheel_radius_m").value),
            wheel_base_m=float(self.get_parameter("wheel_base_m").value),
            left_position_inverted=bool(self.get_parameter("wheel_feedback_left_position_inverted").value),
            right_position_inverted=bool(self.get_parameter("wheel_feedback_right_position_inverted").value),
        )

    def destroy_node(self) -> bool:
        try:
            self.runtime.close()
        except Exception as exc:
            self.get_logger().error(f"drive bridge shutdown stop failed: {exc}")
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: DriveBridgeNode | None = None
    signal_shutdown = False
    try:
        node = DriveBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        signal_shutdown = True
    except Exception as exc:
        print(f"sn15_drive_bridge startup/runtime failed: {exc}", file=sys.stderr)
        raise
    finally:
        if node is not None:
            real_drive = node.runtime.config.real_drive
            node.destroy_node()
        else:
            real_drive = False
        if rclpy.ok():
            rclpy.shutdown()
        if signal_shutdown and real_drive:
            os._exit(0)


def _yaw_to_quaternion(yaw_rad: float) -> tuple[float, float, float, float]:
    half = yaw_rad / 2.0
    return (0.0, 0.0, sin(half), cos(half))
