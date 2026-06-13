from __future__ import annotations

import argparse
import select
import sys
import termios
import tty
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from sn15_bringup.arrow_teleop_core import ArrowTeleopCommand, ArrowTeleopConfig, command_for_key


class ArrowTeleop(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("sn15_arrow_teleop")
        self.config = ArrowTeleopConfig(
            linear_speed_mps=float(args.linear_speed_mps),
            angular_speed_radps=float(args.angular_speed_radps),
            hold_s=float(args.hold_s),
        )
        self.config.validate()
        self._cmd_pub = self.create_publisher(Twist, str(args.cmd_vel_topic), 10)
        self._active_until_s = 0.0
        self._active_command = ArrowTeleopCommand(0.0, 0.0, "stop")
        self._last_label = ""
        self.create_timer(float(args.publish_period_s), self._publish)
        self.get_logger().info(
            "Arrow teleop ready: Up/w=forward Down/s=back Left/a Right/d=turn Space=stop q=quit "
            f"topic={args.cmd_vel_topic}"
        )

    def handle_key(self, key: str) -> bool:
        command = command_for_key(key, self.config)
        if command is None:
            return False
        self._active_command = command
        self._active_until_s = monotonic() + self.config.hold_s if not command.quit else 0.0
        self._publish_command(command)
        if command.label != self._last_label:
            self._last_label = command.label
            self.get_logger().info(command.label)
        return command.quit

    def stop(self) -> None:
        self._active_until_s = 0.0
        self._active_command = ArrowTeleopCommand(0.0, 0.0, "stop")
        self._publish_command(self._active_command)

    def _publish(self) -> None:
        if monotonic() <= self._active_until_s:
            self._publish_command(self._active_command)
        else:
            self._publish_command(ArrowTeleopCommand(0.0, 0.0, "stop"))

    def _publish_command(self, command: ArrowTeleopCommand) -> None:
        msg = Twist()
        msg.linear.x = command.linear_x_mps
        msg.angular.z = command.angular_z_radps
        self._cmd_pub.publish(msg)


def _read_key(timeout_s: float = 0.05, sequence_timeout_s: float = 0.12) -> str:
    if not select.select([sys.stdin], [], [], timeout_s)[0]:
        return ""
    first = sys.stdin.read(1)
    if first != "\x1b":
        return first
    # Arrow keys arrive as ESC [ A/B/C/D or ESC O A/B/C/D. Remote terminals can
    # split those bytes over tens of milliseconds, so use a separate timeout.
    if select.select([sys.stdin], [], [], sequence_timeout_s)[0]:
        second = sys.stdin.read(1)
    else:
        return first
    if second not in ("[", "O"):
        return first + second
    if select.select([sys.stdin], [], [], sequence_timeout_s)[0]:
        return first + second + sys.stdin.read(1)
    return first + second


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Drive SN15 manual cmd_vel with terminal arrow keys.")
    parser.add_argument("--cmd-vel-topic", default="/sn15/manual_cmd_vel")
    parser.add_argument("--linear-speed-mps", type=float, default=0.05)
    parser.add_argument("--angular-speed-radps", type=float, default=0.12)
    parser.add_argument("--hold-s", type=float, default=0.35)
    parser.add_argument("--publish-period-s", type=float, default=0.05)
    return parser


def main() -> None:
    args = _build_parser().parse_args()
    if not sys.stdin.isatty():
        raise SystemExit("sn15_arrow_teleop must be run from an interactive terminal")
    rclpy.init()
    node = ArrowTeleop(args)
    old_settings = termios.tcgetattr(sys.stdin)
    print("Use arrow keys or w/a/s/d. Space stops. q quits.", flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = _read_key()
            if key and node.handle_key(key):
                break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
