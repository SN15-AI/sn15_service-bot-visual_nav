from __future__ import annotations

import json
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_bringup.manual_teleop_relay_core import ManualTeleopConfig, ManualTeleopState, TeleopCommand


class ManualTeleopRelay(Node):
    def __init__(self) -> None:
        super().__init__("sn15_manual_teleop")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("linear_speed_mps", 0.05)
        self.declare_parameter("angular_speed_radps", 0.10)
        self.declare_parameter("command_timeout_s", 0.35)
        self.declare_parameter("latch_commands", False)
        self.declare_parameter("publish_period_s", 0.05)
        self.state = ManualTeleopState(
            ManualTeleopConfig(
                linear_speed_mps=float(self.get_parameter("linear_speed_mps").value),
                angular_speed_radps=float(self.get_parameter("angular_speed_radps").value),
                command_timeout_s=float(self.get_parameter("command_timeout_s").value),
                latch_commands=bool(self.get_parameter("latch_commands").value),
            )
        )
        self._last_published = TeleopCommand(0.0, 0.0, False, "stopped")
        self._active_command = TeleopCommand(0.0, 0.0, False, "stopped")
        self._active_until_s = 0.0
        self._cmd_pub = self.create_publisher(Twist, str(self.get_parameter("cmd_vel_topic").value), 10)
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._services = []
        for label in ("forward", "back", "left", "right", "stop"):
            self._services.append(self.create_service(Trigger, f"/{self.get_name()}/{label}", self._handler(label)))
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info(f"SN15 RViz manual teleop relay ready; latch_commands={self.state.config.latch_commands}")

    def _handler(self, label: str):
        def handle(request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
            del request
            try:
                now_s = monotonic()
                command = self.state.command(label, now_s)
                if label == "stop":
                    self._active_until_s = 0.0
                    self._active_command = TeleopCommand(0.0, 0.0, False, "stopped")
                else:
                    self._active_until_s = (
                        float("inf") if self.state.config.latch_commands else now_s + self.state.config.command_timeout_s
                    )
                    self._active_command = command
                self._publish_command(command)
                self._publish_state(command, force=True)
                response.success = True
                response.message = f"{label}: linear={command.linear_x_mps:.3f} angular={command.angular_z_radps:.3f}"
            except Exception as exc:
                response.success = False
                response.message = str(exc)
            return response

        return handle

    def _publish(self) -> None:
        now_s = monotonic()
        if now_s <= self._active_until_s:
            self._publish_command(self._active_command)
        else:
            stopped = TeleopCommand(0.0, 0.0, False, "stopped")
            self._active_command = stopped
            self._publish_command(stopped)

    def _publish_command(self, command: TeleopCommand) -> None:
        msg = Twist()
        msg.linear.x = command.linear_x_mps
        msg.angular.z = command.angular_z_radps
        self._cmd_pub.publish(msg)
        if command != self._last_published:
            self._last_published = command
            self._publish_state(command)

    def _publish_state(self, command: TeleopCommand, *, force: bool = False) -> None:
        del force
        self._state_pub.publish(
            String(
                data=json.dumps(
                    {
                        "active": command.active,
                        "label": command.label,
                        "linear_x_mps": command.linear_x_mps,
                        "angular_z_radps": command.angular_z_radps,
                    },
                    sort_keys=True,
                )
            )
        )


def main() -> None:
    rclpy.init()
    node = ManualTeleopRelay()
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
