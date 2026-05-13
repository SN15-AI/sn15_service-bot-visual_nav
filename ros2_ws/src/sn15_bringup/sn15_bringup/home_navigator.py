from __future__ import annotations

import json
from math import atan2, cos, hypot, sin
from pathlib import Path
from time import monotonic
from typing import Any

from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def normalize_angle(angle_rad: float) -> float:
    while angle_rad > 3.141592653589793:
        angle_rad -= 6.283185307179586
    while angle_rad < -3.141592653589793:
        angle_rad += 6.283185307179586
    return angle_rad


def should_use_local_yaw_alignment(
    current_x_m: float,
    current_y_m: float,
    home_x_m: float,
    home_y_m: float,
    *,
    xy_tolerance_m: float,
) -> bool:
    return hypot(home_x_m - current_x_m, home_y_m - current_y_m) <= xy_tolerance_m


def yaw_alignment_command(
    yaw_error_rad: float,
    *,
    yaw_tolerance_rad: float,
    max_angular_radps: float,
    min_angular_radps: float,
) -> float:
    if abs(yaw_error_rad) <= yaw_tolerance_rad:
        return 0.0
    command = max(-max_angular_radps, min(max_angular_radps, yaw_error_rad))
    if abs(command) < min_angular_radps:
        return min_angular_radps if command > 0.0 else -min_angular_radps
    return command


def bounded_angular_command(
    angular_error_rad: float,
    *,
    max_angular_radps: float,
    min_angular_radps: float,
) -> float:
    if abs(angular_error_rad) < 0.01:
        return 0.0
    command = max(-max_angular_radps, min(max_angular_radps, angular_error_rad))
    if abs(command) < min_angular_radps:
        return min_angular_radps if command > 0.0 else -min_angular_radps
    return command


def local_pose_alignment_command(
    current_x_m: float,
    current_y_m: float,
    current_yaw_rad: float,
    home_x_m: float,
    home_y_m: float,
    home_yaw_rad: float,
    *,
    xy_tolerance_m: float,
    yaw_tolerance_rad: float,
    heading_gate_rad: float,
    rotate_only_heading_rad: float,
    max_linear_mps: float,
    min_linear_mps: float,
    max_angular_radps: float,
    min_angular_radps: float,
) -> tuple[float, float, str, float, float, float]:
    dx_m = home_x_m - current_x_m
    dy_m = home_y_m - current_y_m
    distance_m = hypot(dx_m, dy_m)
    final_yaw_error_rad = normalize_angle(home_yaw_rad - current_yaw_rad)
    if distance_m <= xy_tolerance_m:
        angular = yaw_alignment_command(
            final_yaw_error_rad,
            yaw_tolerance_rad=yaw_tolerance_rad,
            max_angular_radps=max_angular_radps,
            min_angular_radps=min_angular_radps,
        )
        return 0.0, angular, "final_yaw", distance_m, final_yaw_error_rad, final_yaw_error_rad

    target_heading_rad = atan2(dy_m, dx_m)
    heading_error_rad = normalize_angle(target_heading_rad - current_yaw_rad)
    angular = bounded_angular_command(
        heading_error_rad,
        max_angular_radps=max_angular_radps,
        min_angular_radps=min_angular_radps,
    )
    if abs(heading_error_rad) > rotate_only_heading_rad:
        return 0.0, angular, "turn_to_home", distance_m, heading_error_rad, final_yaw_error_rad

    forward_m = cos(current_yaw_rad) * dx_m + sin(current_yaw_rad) * dy_m
    lateral_m = -sin(current_yaw_rad) * dx_m + cos(current_yaw_rad) * dy_m
    if forward_m <= 0.0:
        return 0.0, angular, "turn_to_home", distance_m, heading_error_rad, final_yaw_error_rad

    curvature = 2.0 * lateral_m / max(distance_m * distance_m, 1e-6)
    distance_limited_linear = min(max_linear_mps, max(min_linear_mps, distance_m * 0.35))
    if abs(curvature) < 1e-6:
        linear = distance_limited_linear
        angular = 0.0
    else:
        curvature_limited_linear = max_angular_radps / abs(curvature)
        if curvature_limited_linear < min_linear_mps:
            return 0.0, angular, "turn_to_home", distance_m, heading_error_rad, final_yaw_error_rad
        linear = min(distance_limited_linear, curvature_limited_linear)
        angular = curvature * linear
        if abs(heading_error_rad) > heading_gate_rad and abs(angular) < min_angular_radps:
            angular = min_angular_radps if angular >= 0.0 else -min_angular_radps
    angular = max(-max_angular_radps, min(max_angular_radps, angular))
    return linear, angular, "drive_to_home", distance_m, heading_error_rad, final_yaw_error_rad


class HomeNavigator(Node):
    def __init__(self) -> None:
        super().__init__("sn15_home_navigator")
        self.declare_parameter("home_path", "/home/sn15/code/sn15-chinna/maps/vijayawada_office_keepout_mask.home.json")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("cancel_service", "/navigate_to_pose/_action/cancel_goal")
        self.declare_parameter("current_pose_topic", "/sn15_map_odom_anchor/state")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_nav")
        self.declare_parameter("goal_checker_selector_topic", "goal_checker_selector")
        self.declare_parameter("default_goal_checker_id", "goal_checker")
        self.declare_parameter("home_goal_checker_id", "precise_home_goal_checker")
        self.declare_parameter("current_pose_timeout_s", 1.5)
        self.declare_parameter("local_yaw_align_enabled", True)
        self.declare_parameter("local_yaw_align_xy_tolerance_m", 0.08)
        self.declare_parameter("local_yaw_align_yaw_tolerance_rad", 0.04)
        self.declare_parameter("local_yaw_align_max_duration_s", 12.0)
        self.declare_parameter("local_yaw_align_max_angular_radps", 0.12)
        self.declare_parameter("local_yaw_align_min_angular_radps", 0.04)
        self.declare_parameter("local_yaw_align_no_progress_timeout_s", 3.0)
        self.declare_parameter("local_yaw_align_min_progress_rad", 0.03)
        self.declare_parameter("local_yaw_align_max_map_drift_m", 0.75)
        self.declare_parameter("local_pose_align_xy_goal_tolerance_m", 0.08)
        self.declare_parameter("local_pose_align_heading_gate_rad", 0.35)
        self.declare_parameter("local_pose_align_rotate_only_heading_rad", 1.20)
        self.declare_parameter("local_pose_align_max_linear_mps", 0.08)
        self.declare_parameter("local_pose_align_min_linear_mps", 0.025)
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
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._cmd_pub = self.create_publisher(Twist, str(self.get_parameter("cmd_vel_topic").value), 10)
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._goal_checker_pub = self.create_publisher(
            String,
            str(self.get_parameter("goal_checker_selector_topic").value),
            state_qos,
        )
        self.create_subscription(String, str(self.get_parameter("current_pose_topic").value), self._on_current_pose, 10)
        self._go_home_srv = self.create_service(Trigger, "~/go_home", self._on_go_home)
        self._dispatch_timer = self.create_timer(0.10, self._on_dispatch_timer)
        self._active_goal = None
        self._pending_goal: NavigateToPose.Goal | None = None
        self._pending_mode = "nav2"
        self._pending_ready_at_s: float | None = None
        self._latest_pose: tuple[float, float, float] | None = None
        self._latest_pose_wall_s: float | None = None
        self._local_align_goal: NavigateToPose.Goal | None = None
        self._local_align_start_pose: tuple[float, float, float] | None = None
        self._local_align_started_s: float | None = None
        self._local_align_last_progress_error: float | None = None
        self._local_align_last_progress_s: float | None = None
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
        self._pending_mode = "local_pose_align" if self._should_use_local_pose_align(goal) else "nav2"
        self._pending_ready_at_s = None
        response.success = True
        response.message = (
            f"go home queued via {self._pending_mode}: "
            f"x={goal.pose.pose.position.x:.3f}, y={goal.pose.pose.position.y:.3f}, "
            f"frame={goal.pose.header.frame_id}"
        )
        self._publish_state("queued", response.message)
        return response

    def _on_dispatch_timer(self) -> None:
        if self._local_align_goal is not None:
            self._tick_local_yaw_alignment()
            return
        if self._pending_goal is None:
            return
        if self._pending_ready_at_s is None:
            self._stop_manual_and_missions()
            self._prepare_drive_for_navigation()
            self._cancel_active_nav2_goals()
            settle_s = float(self.get_parameter("pre_navigation_settle_s").value)
            self._pending_ready_at_s = monotonic() + max(0.0, settle_s)
            self._publish_state(
                "preparing",
                f"drive re-arm/safety reset requested; dispatching {self._pending_mode} home goal in {settle_s:.2f}s",
            )
            return
        if monotonic() < self._pending_ready_at_s:
            return
        goal = self._pending_goal
        mode = self._pending_mode
        self._pending_goal = None
        self._pending_ready_at_s = None
        self._pending_mode = "nav2"
        if mode == "local_pose_align":
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._start_local_pose_alignment(goal)
            return
        if not self._nav_client.server_is_ready():
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._publish_state("rejected", "NavigateToPose action server is not ready")
            return
        self._select_goal_checker(str(self.get_parameter("home_goal_checker_id").value))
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

    def _on_current_pose(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        pose = payload.get("current_map_base")
        if not isinstance(pose, dict):
            return
        try:
            self._latest_pose = (float(pose["x_m"]), float(pose["y_m"]), float(pose["yaw_rad"]))
            self._latest_pose_wall_s = monotonic()
        except (KeyError, TypeError, ValueError):
            return

    def _latest_pose_is_fresh(self) -> bool:
        if self._latest_pose is None or self._latest_pose_wall_s is None:
            return False
        return monotonic() - self._latest_pose_wall_s <= float(self.get_parameter("current_pose_timeout_s").value)

    def _goal_yaw(self, goal: NavigateToPose.Goal) -> float:
        orientation = goal.pose.pose.orientation
        return 2.0 * atan2(float(orientation.z), float(orientation.w))

    def _should_use_local_pose_align(self, goal: NavigateToPose.Goal) -> bool:
        if not bool(self.get_parameter("local_yaw_align_enabled").value):
            return False
        if not self._latest_pose_is_fresh():
            return False
        assert self._latest_pose is not None
        return should_use_local_yaw_alignment(
            self._latest_pose[0],
            self._latest_pose[1],
            float(goal.pose.pose.position.x),
            float(goal.pose.pose.position.y),
            xy_tolerance_m=float(self.get_parameter("local_yaw_align_xy_tolerance_m").value),
        )

    def _start_local_pose_alignment(self, goal: NavigateToPose.Goal) -> None:
        if not self._latest_pose_is_fresh() or self._latest_pose is None:
            self._publish_state("failed", "current map pose is stale before local pose alignment")
            return
        self._local_align_goal = goal
        self._local_align_start_pose = self._latest_pose
        self._local_align_started_s = monotonic()
        self._local_align_last_progress_error = None
        self._local_align_last_progress_s = self._local_align_started_s
        self._publish_zero_cmd()
        self._publish_state(
            "local_pose_align_started",
            "near saved home; using bounded local pose alignment through cmd_vel_nav",
        )

    def _tick_local_yaw_alignment(self) -> None:
        goal = self._local_align_goal
        if goal is None:
            return
        if not self._latest_pose_is_fresh() or self._latest_pose is None:
            self._finish_local_pose_alignment("failed", "current map pose is stale during local pose alignment")
            return
        now_s = monotonic()
        started_s = self._local_align_started_s or now_s
        if now_s - started_s > float(self.get_parameter("local_yaw_align_max_duration_s").value):
            self._finish_local_pose_alignment("failed", "local pose alignment timed out")
            return
        current_x, current_y, current_yaw = self._latest_pose
        start_pose = self._local_align_start_pose
        if start_pose is None:
            self._finish_local_pose_alignment("failed", "local pose alignment has no start pose")
            return
        map_drift_m = hypot(current_x - start_pose[0], current_y - start_pose[1])
        max_map_drift_m = float(self.get_parameter("local_yaw_align_max_map_drift_m").value)
        if map_drift_m > max_map_drift_m:
            self._finish_local_pose_alignment(
                "failed",
                f"local pose alignment exceeded map drift guard: {map_drift_m:.3f}m > {max_map_drift_m:.3f}m",
            )
            return
        home_x = float(goal.pose.pose.position.x)
        home_y = float(goal.pose.pose.position.y)
        home_yaw = self._goal_yaw(goal)
        linear, angular, phase, home_distance_m, phase_error, final_yaw_error = local_pose_alignment_command(
            current_x,
            current_y,
            current_yaw,
            home_x,
            home_y,
            home_yaw,
            xy_tolerance_m=float(self.get_parameter("local_pose_align_xy_goal_tolerance_m").value),
            yaw_tolerance_rad=float(self.get_parameter("local_yaw_align_yaw_tolerance_rad").value),
            heading_gate_rad=float(self.get_parameter("local_pose_align_heading_gate_rad").value),
            rotate_only_heading_rad=float(self.get_parameter("local_pose_align_rotate_only_heading_rad").value),
            max_linear_mps=float(self.get_parameter("local_pose_align_max_linear_mps").value),
            min_linear_mps=float(self.get_parameter("local_pose_align_min_linear_mps").value),
            max_angular_radps=float(self.get_parameter("local_yaw_align_max_angular_radps").value),
            min_angular_radps=float(self.get_parameter("local_yaw_align_min_angular_radps").value),
        )
        if linear == 0.0 and angular == 0.0:
            self._finish_local_pose_alignment("finished", "local pose alignment reached saved home pose")
            return
        progress_error = home_distance_m if phase == "drive_to_home" else abs(phase_error)
        self._update_local_pose_progress(progress_error, now_s)
        if self._local_align_last_progress_s is not None and (
            now_s - self._local_align_last_progress_s
            > float(self.get_parameter("local_yaw_align_no_progress_timeout_s").value)
        ):
            self._finish_local_pose_alignment("failed", "local pose alignment made no observed progress")
            return
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self._cmd_pub.publish(msg)
        self._publish_state(
            "local_pose_align_active",
            f"phase={phase} distance_m={home_distance_m:.3f} phase_error_rad={phase_error:.3f} "
            f"final_yaw_error_rad={final_yaw_error:.3f} linear_x={linear:.3f} angular_z={angular:.3f} "
            f"map_drift_m={map_drift_m:.3f}",
        )

    def _update_local_pose_progress(self, error: float, now_s: float) -> None:
        min_progress = float(self.get_parameter("local_yaw_align_min_progress_rad").value)
        if self._local_align_last_progress_error is None:
            self._local_align_last_progress_error = abs(error)
            self._local_align_last_progress_s = now_s
            return
        if self._local_align_last_progress_error - abs(error) >= min_progress:
            self._local_align_last_progress_error = abs(error)
            self._local_align_last_progress_s = now_s

    def _finish_local_pose_alignment(self, state: str, detail: str) -> None:
        self._publish_zero_cmd()
        self._local_align_goal = None
        self._local_align_start_pose = None
        self._local_align_started_s = None
        self._local_align_last_progress_error = None
        self._local_align_last_progress_s = None
        self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
        self._publish_state(state, detail)

    def _publish_zero_cmd(self) -> None:
        self._cmd_pub.publish(Twist())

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
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._publish_state("rejected", f"NavigateToPose goal request failed: {exc}")
            return
        if not goal_handle.accepted:
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._publish_state("rejected", "NavigateToPose rejected saved home goal")
            return
        self._active_goal = goal_handle
        self._publish_state("accepted", "NavigateToPose accepted saved home goal")
        goal_handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._publish_state("failed", f"go home result failed: {exc}")
            return
        self._active_goal = None
        self._publish_state("finished", f"go home finished with status={result.status}")
        self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))

    def _publish_state(self, state: str, detail: str) -> None:
        if state in {
            "queued",
            "preparing",
            "local_yaw_align_started",
            "local_yaw_align_active",
            "local_pose_align_started",
            "local_pose_align_active",
            "requested",
            "accepted",
            "finished",
            "failed",
            "rejected",
        }:
            self.get_logger().info(f"{state}: {detail}")
        self._state_pub.publish(
            String(
                data=json.dumps(
                    {
                        "state": state,
                        "detail": detail,
                        "latest_pose_fresh": self._latest_pose_is_fresh(),
                    },
                    sort_keys=True,
                )
            )
        )

    def _select_goal_checker(self, goal_checker_id: str) -> None:
        if goal_checker_id:
            self._goal_checker_pub.publish(String(data=goal_checker_id))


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
