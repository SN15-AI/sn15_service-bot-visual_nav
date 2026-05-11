from __future__ import annotations

import json
from time import monotonic

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_bringup.safety_gate_core import SafetyGateConfig, clamp_velocity


class SafetyCmdVelGate(Node):
    def __init__(self) -> None:
        super().__init__("sn15_safety_gate")
        self.declare_parameter("watchdog_timeout_s", 0.35)
        self.declare_parameter("zero_publish_period_s", 0.05)
        self.declare_parameter("state_publish_period_s", 1.0)
        self.declare_parameter("max_linear_mps", 0.12)
        self.declare_parameter("max_angular_radps", 0.25)
        self.declare_parameter("enforce_vslam_health", True)
        self.config = SafetyGateConfig(
            watchdog_timeout_s=float(self.get_parameter("watchdog_timeout_s").value),
            zero_publish_period_s=float(self.get_parameter("zero_publish_period_s").value),
            state_publish_period_s=float(self.get_parameter("state_publish_period_s").value),
            max_linear_mps=float(self.get_parameter("max_linear_mps").value),
            max_angular_radps=float(self.get_parameter("max_angular_radps").value),
        )
        self.config.validate()
        self._estopped = True
        self._estop_reason = "startup latch"
        self._last_input_s: float | None = None
        self._last_state_publish_s = 0.0
        self._last_state_payload: dict[str, object] = {}
        self._vslam_ever_ready = False
        self._cmd_pub = self.create_publisher(Twist, "cmd_vel_out", 10)
        state_qos = QoSProfile(depth=1)
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._cmd_sub = self.create_subscription(Twist, "cmd_vel_in", self._on_cmd_vel, 10)
        self._estop_sub = self.create_subscription(Bool, "~/estop_cmd", self._on_estop_cmd, 10)
        self._reset_sub = self.create_subscription(Bool, "~/reset_cmd", self._on_reset_cmd, 10)
        self._vslam_health_sub = self.create_subscription(String, "/sn15_vslam_gate/health", self._on_vslam_health, state_qos)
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
        limited = self._clamp_twist(msg)
        self._cmd_pub.publish(limited)
        self._publish_state(
            "forwarded",
            linear_x=limited.linear.x,
            angular_z=limited.angular.z,
            raw_linear_x=msg.linear.x,
            raw_angular_z=msg.angular.z,
            clamped=limited.linear.x != msg.linear.x or limited.angular.z != msg.angular.z,
        )

    def _on_timer(self) -> None:
        if self._estopped:
            self._publish_zero()
            self._publish_state("estopped", detail=self._estop_reason, force=False)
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
            if self._vslam_ever_ready:
                self._latch_estop("VSLAM health JSON invalid")
            return
        ready = bool(payload.get("ready", False))
        reason = str(payload.get("reason", "VSLAM gate not ready"))
        if ready:
            self._vslam_ever_ready = True
            return
        if self._vslam_ever_ready:
            self._latch_estop(f"VSLAM gate not ready: {reason}")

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

    def _publish_zero(self) -> None:
        self._cmd_pub.publish(Twist())

    def _clamp_twist(self, msg: Twist) -> Twist:
        limited = Twist()
        limited.linear.x = clamp_velocity(float(msg.linear.x), self.config.max_linear_mps)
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
