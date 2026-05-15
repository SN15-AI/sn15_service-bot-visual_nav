from __future__ import annotations

from dataclasses import dataclass

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


@dataclass(frozen=True)
class LifecycleGuardConfig:
    target_node: str
    retry_period_s: float
    max_attempts: int

    def validate(self) -> None:
        if not self.target_node.startswith("/"):
            raise ValueError("target_node must be an absolute node name")
        if self.retry_period_s <= 0.0:
            raise ValueError("retry_period_s must be positive")
        if self.max_attempts < 1:
            raise ValueError("max_attempts must be >= 1")


class LifecycleActiveGuard(Node):
    def __init__(self) -> None:
        super().__init__("sn15_lifecycle_active_guard")
        self.declare_parameter("target_node", "/map_server")
        self.declare_parameter("retry_period_s", 1.0)
        self.declare_parameter("max_attempts", 30)

        self.config = LifecycleGuardConfig(
            target_node=str(self.get_parameter("target_node").value),
            retry_period_s=float(self.get_parameter("retry_period_s").value),
            max_attempts=int(self.get_parameter("max_attempts").value),
        )
        self.config.validate()

        self._attempts = 0
        self._pending = False
        self._done = False
        self._get_state = self.create_client(GetState, f"{self.config.target_node}/get_state")
        self._change_state = self.create_client(ChangeState, f"{self.config.target_node}/change_state")
        self._timer = self.create_timer(self.config.retry_period_s, self._tick)
        self.get_logger().info(f"Watching {self.config.target_node} until it reaches ACTIVE")

    def _tick(self) -> None:
        if self._done or self._pending:
            return
        if self._attempts >= self.config.max_attempts:
            self.get_logger().error(
                f"{self.config.target_node} did not reach ACTIVE after {self._attempts} attempts"
            )
            self._done = True
            self._timer.cancel()
            return
        if not self._get_state.service_is_ready() or not self._change_state.service_is_ready():
            self._attempts += 1
            self.get_logger().warn(f"Lifecycle services for {self.config.target_node} are not ready yet")
            return

        self._pending = True
        future = self._get_state.call_async(GetState.Request())
        future.add_done_callback(self._on_state)

    def _on_state(self, future) -> None:  # type: ignore[no-untyped-def]
        try:
            state_id = int(future.result().current_state.id)
        except Exception as exc:  # pragma: no cover - defensive ROS client path
            self._pending = False
            self._attempts += 1
            self.get_logger().warn("Failed to query lifecycle state for %s: %s", self.config.target_node, exc)
            return

        if state_id == State.PRIMARY_STATE_ACTIVE:
            self._done = True
            self._pending = False
            self._timer.cancel()
            self.get_logger().info(f"{self.config.target_node} is ACTIVE")
            return

        transition_id = None
        transition_name = ""
        if state_id == State.PRIMARY_STATE_UNCONFIGURED:
            transition_id = Transition.TRANSITION_CONFIGURE
            transition_name = "configure"
        elif state_id == State.PRIMARY_STATE_INACTIVE:
            transition_id = Transition.TRANSITION_ACTIVATE
            transition_name = "activate"
        else:
            self._pending = False
            self._attempts += 1
            self.get_logger().warn(
                f"{self.config.target_node} is in lifecycle state {state_id}; waiting before retry"
            )
            return

        request = ChangeState.Request()
        request.transition.id = transition_id
        request.transition.label = transition_name
        self.get_logger().info(f"Requesting {transition_name} for {self.config.target_node}")
        transition_future = self._change_state.call_async(request)
        transition_future.add_done_callback(self._on_transition)

    def _on_transition(self, future) -> None:  # type: ignore[no-untyped-def]
        self._pending = False
        self._attempts += 1
        try:
            success = bool(future.result().success)
        except Exception as exc:  # pragma: no cover - defensive ROS client path
            self.get_logger().warn("Lifecycle transition call for %s failed: %s", self.config.target_node, exc)
            return
        if not success:
            self.get_logger().warn(f"Lifecycle transition for {self.config.target_node} was rejected; retrying")


def main() -> None:
    rclpy.init()
    node = LifecycleActiveGuard()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
