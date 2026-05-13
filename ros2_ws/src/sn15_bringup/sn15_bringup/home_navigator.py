from __future__ import annotations

import json
from math import cos, sin
from pathlib import Path
from time import monotonic
from typing import Any

from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class HomeNavigator(Node):
    def __init__(self) -> None:
        super().__init__("sn15_home_navigator")
        self.declare_parameter("home_path", "/home/sn15/code/sn15-chinna/maps/vijayawada_office_keepout_mask.home.json")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("cancel_service", "/navigate_to_pose/_action/cancel_goal")
        self.declare_parameter(
            "stop_services",
            [
                "/sn15_manual_teleop/stop",
                "/sn15_exploration_mission/stop",
                "/sn15_round_trip_mission/cancel",
            ],
        )
        self.declare_parameter(
            "pre_navigation_services",
            [
                "/sn15_drive_bridge/lock_wheels",
                "/sn15_safety_gate/reset",
            ],
        )
        self.declare_parameter("pre_navigation_settle_s", 0.40)

        self._nav_client = ActionClient(self, NavigateToPose, str(self.get_parameter("action_server").value))
        self._cancel_client = self.create_client(CancelGoal, str(self.get_parameter("cancel_service").value))
        self._stop_clients = [
            self.create_client(Trigger, str(service_name))
            for service_name in self.get_parameter("stop_services").value
        ]
        self._pre_navigation_clients = [
            (str(service_name), self.create_client(Trigger, str(service_name)))
            for service_name in self.get_parameter("pre_navigation_services").value
        ]
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._go_home_srv = self.create_service(Trigger, "~/go_home", self._on_go_home)
        self._dispatch_timer = self.create_timer(0.10, self._on_dispatch_timer)
        self._active_goal = None
        self._pending_goal: NavigateToPose.Goal | None = None
        self._pending_ready_at_s: float | None = None
        self.get_logger().info("SN15 home navigator ready")

    def _on_go_home(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        try:
            goal = self._load_home_goal()
        except Exception as exc:
            response.success = False
            response.message = f"home pose unavailable: {exc}"
            self._publish_state("rejected", response.message)
            return response

        self._pending_goal = goal
        self._pending_ready_at_s = None
        response.success = True
        response.message = (
            "go home queued: "
            f"x={goal.pose.pose.position.x:.3f}, y={goal.pose.pose.position.y:.3f}, "
            f"frame={goal.pose.header.frame_id}"
        )
        self._publish_state("queued", response.message)
        return response

    def _on_dispatch_timer(self) -> None:
        if self._pending_goal is None:
            return
        if self._pending_ready_at_s is None:
            self._stop_manual_and_missions()
            self._prepare_drive_for_navigation()
            self._cancel_active_nav2_goals()
            settle_s = float(self.get_parameter("pre_navigation_settle_s").value)
            self._pending_ready_at_s = monotonic() + max(0.0, settle_s)
            self._publish_state("preparing", f"drive re-arm/safety reset requested; dispatching home goal in {settle_s:.2f}s")
            return
        if monotonic() < self._pending_ready_at_s:
            return
        goal = self._pending_goal
        self._pending_goal = None
        self._pending_ready_at_s = None
        if not self._nav_client.server_is_ready():
            self._publish_state("rejected", "NavigateToPose action server is not ready")
            return
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)
        self._publish_state(
            "requested",
            "go home requested: "
            f"x={goal.pose.pose.position.x:.3f}, y={goal.pose.pose.position.y:.3f}, "
            f"frame={goal.pose.header.frame_id}",
        )

    def _load_home_goal(self) -> NavigateToPose.Goal:
        home_path = Path(str(self.get_parameter("home_path").value)).expanduser()
        with home_path.open("r", encoding="utf-8") as handle:
            payload: dict[str, Any] = json.load(handle)
        pose = payload.get("pose")
        if not isinstance(pose, dict):
            raise ValueError(f"{home_path} does not contain a pose object")
        frame_id = str(payload.get("frame_id") or "map")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(pose["x_m"])
        goal.pose.pose.position.y = float(pose["y_m"])
        goal.pose.pose.position.z = 0.0
        yaw = float(pose["yaw_rad"])
        goal.pose.pose.orientation.z = sin(yaw / 2.0)
        goal.pose.pose.orientation.w = cos(yaw / 2.0)
        return goal

    def _stop_manual_and_missions(self) -> None:
        for client in self._stop_clients:
            if not client.service_is_ready():
                continue
            client.call_async(Trigger.Request())

    def _prepare_drive_for_navigation(self) -> None:
        for service_name, client in self._pre_navigation_clients:
            if not client.service_is_ready():
                self._publish_state("pre_navigation_service_unavailable", service_name)
                continue
            client.call_async(Trigger.Request())

    def _cancel_active_nav2_goals(self) -> None:
        if not self._cancel_client.service_is_ready():
            return
        request = CancelGoal.Request()
        request.goal_info = GoalInfo()
        request.goal_info.stamp = Time(sec=0, nanosec=0)
        self._cancel_client.call_async(request)

    def _on_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._publish_state("rejected", f"NavigateToPose goal request failed: {exc}")
            return
        if not goal_handle.accepted:
            self._publish_state("rejected", "NavigateToPose rejected saved home goal")
            return
        self._active_goal = goal_handle
        self._publish_state("accepted", "NavigateToPose accepted saved home goal")
        goal_handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._publish_state("failed", f"go home result failed: {exc}")
            return
        self._active_goal = None
        self._publish_state("finished", f"go home finished with status={result.status}")

    def _publish_state(self, state: str, detail: str) -> None:
        self._state_pub.publish(String(data=json.dumps({"state": state, "detail": detail}, sort_keys=True)))


def main() -> None:
    rclpy.init()
    node = HomeNavigator()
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
