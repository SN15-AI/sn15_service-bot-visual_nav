from __future__ import annotations

import json
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from sn15_bringup.cmd_vel_mux_core import CmdVelMuxConfig, TimedTwist, select_cmd_vel


class CmdVelMux(Node):
    def __init__(self) -> None:
        super().__init__("sn15_cmd_vel_mux")
        self.declare_parameter("source_timeout_s", 0.35)
        self.declare_parameter("publish_period_s", 0.05)
        self.declare_parameter("min_active_linear_mps", 0.005)
        self.declare_parameter("min_active_angular_radps", 0.01)
        self.declare_parameter("extra_manual_cmd_vel_topic", "")
        self.config = CmdVelMuxConfig(
            source_timeout_s=float(self.get_parameter("source_timeout_s").value),
            min_active_linear_mps=float(self.get_parameter("min_active_linear_mps").value),
            min_active_angular_radps=float(self.get_parameter("min_active_angular_radps").value),
        )
        self.config.validate()
        self._manual: TimedTwist | None = None
        self._recovery: TimedTwist | None = None
        self._nav: TimedTwist | None = None
        self._last_source = ""
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel_out", 10)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(Twist, "manual_cmd_vel", lambda msg: self._store("manual", msg), 10)
        extra_manual_topic = str(self.get_parameter("extra_manual_cmd_vel_topic").value).strip()
        if extra_manual_topic:
            self.create_subscription(Twist, extra_manual_topic, lambda msg: self._store("manual", msg), 10)
            self.get_logger().info(
                f"SN15 command velocity mux also listening for manual input on {extra_manual_topic}"
            )
        self.create_subscription(Twist, "recovery_cmd_vel", lambda msg: self._store("recovery", msg), 10)
        self.create_subscription(Twist, "nav_cmd_vel", lambda msg: self._store("nav", msg), 10)
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info("SN15 command velocity mux ready")

    def _store(self, source: str, msg: Twist) -> None:
        command = TimedTwist(float(msg.linear.x), float(msg.angular.z), monotonic())
        if source == "manual":
            self._manual = command
        elif source == "recovery":
            self._recovery = command
        elif source == "nav":
            self._nav = command

    def _publish(self) -> None:
        now_s = monotonic()
        selected = select_cmd_vel(
            manual=self._manual,
            recovery=self._recovery,
            nav=self._nav,
            now_s=now_s,
            config=self.config,
        )
        msg = Twist()
        msg.linear.x = selected.linear_x_mps
        msg.angular.z = selected.angular_z_radps
        self._cmd_pub.publish(msg)
        if selected.source != self._last_source:
            self._last_source = selected.source
            self._state_pub.publish(
                String(
                    data=json.dumps(
                        {
                            "source": selected.source,
                            "linear_x_mps": selected.linear_x_mps,
                            "angular_z_radps": selected.angular_z_radps,
                        },
                        sort_keys=True,
                    )
                )
            )


def main() -> None:
    rclpy.init()
    node = CmdVelMux()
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
