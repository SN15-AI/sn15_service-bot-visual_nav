from __future__ import annotations

import json
from math import atan2, cos, hypot, sin
from pathlib import Path
from time import monotonic
from typing import Any

from action_msgs.msg import GoalInfo, GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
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


def should_use_local_pose_alignment(
    current_x_m: float,
    current_y_m: float,
    home_x_m: float,
    home_y_m: float,
    *,
    max_distance_m: float,
) -> bool:
    return hypot(home_x_m - current_x_m, home_y_m - current_y_m) <= max_distance_m


def should_use_local_yaw_alignment(
    current_x_m: float,
    current_y_m: float,
    home_x_m: float,
    home_y_m: float,
    *,
    xy_tolerance_m: float,
) -> bool:
    return should_use_local_pose_alignment(
        current_x_m,
        current_y_m,
        home_x_m,
        home_y_m,
        max_distance_m=xy_tolerance_m,
    )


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
    if forward_m <= 0.0:
        return 0.0, angular, "turn_to_home", distance_m, heading_error_rad, final_yaw_error_rad
    if abs(heading_error_rad) > heading_gate_rad:
        return 0.0, angular, "turn_to_home", distance_m, heading_error_rad, final_yaw_error_rad

    distance_limited_linear = min(max_linear_mps, max(min_linear_mps, distance_m * 0.35))
    heading_scale = max(0.35, cos(abs(heading_error_rad)))
    linear = distance_limited_linear * heading_scale
    angular = max(-max_angular_radps, min(max_angular_radps, angular))
    return linear, angular, "drive_to_home", distance_m, heading_error_rad, final_yaw_error_rad


def local_pose_alignment_duration_budget_s(
    start_x_m: float,
    start_y_m: float,
    start_yaw_rad: float,
    home_x_m: float,
    home_y_m: float,
    home_yaw_rad: float,
    *,
    max_linear_mps: float,
    max_angular_radps: float,
    min_duration_s: float,
    max_duration_s: float,
    margin_s: float,
) -> float:
    distance_s = hypot(home_x_m - start_x_m, home_y_m - start_y_m) / max(max_linear_mps, 1e-3)
    yaw_s = abs(normalize_angle(home_yaw_rad - start_yaw_rad)) / max(max_angular_radps, 1e-3)
    budget_s = margin_s + distance_s + yaw_s
    return max(min_duration_s, min(max_duration_s, budget_s))


def select_path_staging_waypoint(
    path_xy: list[tuple[float, float]],
    *,
    target_distance_m: float,
    min_distance_m: float,
    max_distance_m: float,
    min_remaining_distance_m: float,
) -> tuple[float, float, float, float] | None:
    """Select a short waypoint along a global path for near-obstacle starts."""
    if len(path_xy) < 2:
        return None
    target_distance_m = max(min_distance_m, min(target_distance_m, max_distance_m))
    cumulative_m = 0.0
    usable_segments: list[tuple[float, float, float, float, float, float]] = []
    prev_x, prev_y = path_xy[0]
    for x_m, y_m in path_xy[1:]:
        segment_m = hypot(x_m - prev_x, y_m - prev_y)
        if segment_m > 1e-4:
            usable_segments.append((prev_x, prev_y, x_m, y_m, cumulative_m, segment_m))
            cumulative_m += segment_m
        prev_x, prev_y = x_m, y_m
    if cumulative_m < min_distance_m + max(0.0, min_remaining_distance_m):
        return None
    target_distance_m = min(target_distance_m, cumulative_m - max(0.0, min_remaining_distance_m))
    if target_distance_m < min_distance_m:
        return None
    for start_x, start_y, end_x, end_y, start_distance_m, segment_m in usable_segments:
        end_distance_m = start_distance_m + segment_m
        if end_distance_m < target_distance_m:
            continue
        ratio = (target_distance_m - start_distance_m) / segment_m
        ratio = max(0.0, min(1.0, ratio))
        x_m = start_x + ratio * (end_x - start_x)
        y_m = start_y + ratio * (end_y - start_y)
        yaw_rad = atan2(end_y - start_y, end_x - start_x)
        return x_m, y_m, yaw_rad, target_distance_m
    return None


class HomeNavigator(Node):
    def __init__(self) -> None:
        super().__init__("sn15_home_navigator")
        self.declare_parameter("home_path", "/home/sn15/code/sn15-chinna/maps/vijayawada_office_keepout_mask.home.json")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("compute_path_action_server", "compute_path_to_pose")
        self.declare_parameter("cancel_service", "/navigate_to_pose/_action/cancel_goal")
        self.declare_parameter("current_pose_topic", "/sn15_map_odom_anchor/state")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_nav")
        self.declare_parameter("safe_cmd_vel_topic", "/sn15/safe_cmd_vel")
        self.declare_parameter("goal_checker_selector_topic", "goal_checker_selector")
        self.declare_parameter("default_goal_checker_id", "goal_checker")
        self.declare_parameter("home_goal_checker_id", "precise_home_goal_checker")
        self.declare_parameter("current_pose_timeout_s", 1.5)
        self.declare_parameter("local_pose_align_enabled", True)
        self.declare_parameter("local_pose_align_max_distance_m", 0.85)
        self.declare_parameter("local_yaw_align_enabled", True)
        self.declare_parameter("local_yaw_align_xy_tolerance_m", 0.08)
        self.declare_parameter("local_yaw_align_yaw_tolerance_rad", 0.04)
        self.declare_parameter("local_yaw_align_max_duration_s", 12.0)
        self.declare_parameter("local_yaw_align_max_angular_radps", 0.12)
        self.declare_parameter("local_yaw_align_min_angular_radps", 0.04)
        self.declare_parameter("local_yaw_align_no_progress_timeout_s", 3.0)
        self.declare_parameter("local_yaw_align_min_progress_rad", 0.03)
        self.declare_parameter("local_yaw_align_max_map_drift_m", 0.75)
        self.declare_parameter("local_pose_align_min_duration_s", 25.0)
        self.declare_parameter("local_pose_align_max_duration_s", 90.0)
        self.declare_parameter("local_pose_align_duration_margin_s", 8.0)
        self.declare_parameter("local_pose_align_max_pose_jump_m", 0.35)
        self.declare_parameter("local_pose_align_xy_goal_tolerance_m", 0.08)
        self.declare_parameter("local_pose_align_heading_gate_rad", 0.35)
        self.declare_parameter("local_pose_align_rotate_only_heading_rad", 0.70)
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
        self.declare_parameter("pre_navigation_service_timeout_s", 2.0)
        self.declare_parameter("pre_navigation_clear_costmaps", True)
        self.declare_parameter(
            "pre_navigation_clear_costmap_services",
            [
                "/local_costmap/clear_entirely_local_costmap",
                "/global_costmap/clear_entirely_global_costmap",
            ],
        )
        self.declare_parameter("cancel_all_before_navigation", True)
        self.declare_parameter("cancel_all_timeout_s", 2.0)
        self.declare_parameter("nav2_home_progress_watchdog_enabled", True)
        self.declare_parameter("nav2_home_no_progress_timeout_s", 18.0)
        self.declare_parameter("nav2_home_min_progress_m", 0.05)
        self.declare_parameter("nav2_home_min_yaw_progress_rad", 0.12)
        self.declare_parameter("nav2_home_distance_growth_watchdog_enabled", False)
        self.declare_parameter("nav2_home_max_distance_growth_m", 1.25)
        self.declare_parameter("nav2_home_distance_growth_timeout_s", 10.0)
        self.declare_parameter("nav2_home_rotate_only_timeout_s", 24.0)
        self.declare_parameter("nav2_home_cmd_passthrough_timeout_s", 2.0)
        self.declare_parameter("path_staging_enabled", True)
        self.declare_parameter("path_staging_min_goal_distance_m", 1.20)
        self.declare_parameter("path_staging_target_distance_m", 0.70)
        self.declare_parameter("path_staging_min_distance_m", 0.35)
        self.declare_parameter("path_staging_max_distance_m", 1.00)
        self.declare_parameter("path_staging_min_remaining_distance_m", 0.60)
        self.declare_parameter("path_staging_planner_id", "GridBased")
        self.declare_parameter("path_staging_timeout_s", 3.0)

        self._nav_client = ActionClient(self, NavigateToPose, str(self.get_parameter("action_server").value))
        self._path_client = ActionClient(
            self,
            ComputePathToPose,
            str(self.get_parameter("compute_path_action_server").value),
        )
        self._cancel_client = self.create_client(CancelGoal, str(self.get_parameter("cancel_service").value))
        self._stop_clients = [
            self.create_client(Trigger, str(service_name))
            for service_name in self.get_parameter("stop_services").value
        ]
        self._pre_navigation_clients = [
            (str(service_name), self.create_client(Trigger, str(service_name)))
            for service_name in self.get_parameter("pre_navigation_services").value
        ]
        self._clear_costmap_clients = [
            (str(service_name), self.create_client(ClearEntireCostmap, str(service_name)))
            for service_name in self.get_parameter("pre_navigation_clear_costmap_services").value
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
        self.create_subscription(Twist, str(self.get_parameter("cmd_vel_topic").value), self._on_nav_cmd, 10)
        self.create_subscription(Twist, str(self.get_parameter("safe_cmd_vel_topic").value), self._on_safe_cmd, 10)
        self._go_home_srv = self.create_service(Trigger, "~/go_home", self._on_go_home)
        self._save_home_srv = self.create_service(Trigger, "~/save_current_pose_as_home", self._on_save_home)
        self._save_home_client = self.create_client(Trigger, "/sn15_map_odom_anchor/save_current_pose_as_home")
        self._dispatch_timer = self.create_timer(0.10, self._on_dispatch_timer)
        self._active_goal = None
        self._active_nav2_home_goal: NavigateToPose.Goal | None = None
        self._active_nav2_home_started_s: float | None = None
        self._active_nav2_home_start_distance_m: float | None = None
        self._active_nav2_home_best_distance_m: float | None = None
        self._active_nav2_home_last_yaw_rad: float | None = None
        self._active_nav2_home_last_yaw_progress_s: float | None = None
        self._active_nav2_home_rotate_only_started_s: float | None = None
        self._active_nav2_home_distance_growth_started_s: float | None = None
        self._active_nav2_home_passthrough_blocked_started_s: float | None = None
        self._active_nav2_home_last_progress_s: float | None = None
        self._active_nav2_home_cancel_future: Any | None = None
        self._pending_goal: NavigateToPose.Goal | None = None
        self._pending_mode = "nav2"
        self._pending_ready_at_s: float | None = None
        self._pending_cancel_future: Any | None = None
        self._pending_cancel_started_s: float | None = None
        self._pending_preflight_futures: list[tuple[str, Any]] = []
        self._pending_preflight_started_s: float | None = None
        self._pending_path_final_goal: NavigateToPose.Goal | None = None
        self._pending_path_goal_future: Any | None = None
        self._pending_path_result_future: Any | None = None
        self._pending_path_started_s: float | None = None
        self._latest_pose: tuple[float, float, float] | None = None
        self._latest_pose_wall_s: float | None = None
        self._latest_nav_cmd: Twist | None = None
        self._latest_nav_cmd_wall_s: float | None = None
        self._latest_safe_cmd: Twist | None = None
        self._latest_safe_cmd_wall_s: float | None = None
        self._local_align_goal: NavigateToPose.Goal | None = None
        self._local_align_start_pose: tuple[float, float, float] | None = None
        self._local_align_started_s: float | None = None
        self._local_align_deadline_s: float | None = None
        self._local_align_previous_pose: tuple[float, float, float] | None = None
        self._local_align_last_progress_error: float | None = None
        self._local_align_last_progress_s: float | None = None
        self._local_align_last_progress_phase: str | None = None
        self._active_nav2_home_phase = "final"
        self._active_nav2_home_followup_goal: NavigateToPose.Goal | None = None
        self.get_logger().info("SN15 home navigator ready")

    def _on_save_home(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._stop_all_motion_for_pose_reset()
        if not self._save_home_client.service_is_ready():
            response.success = False
            response.message = "map/odom anchor save-home service is not ready"
            self._publish_state("save_home_rejected", response.message)
            return response
        future = self._save_home_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_save_home_result)
        response.success = True
        response.message = (
            "save-home requested safely: stopped teleop/missions, canceled active Nav2 goals, "
            "published zero velocity, then requested map pose persistence"
        )
        self._publish_state("save_home_requested", response.message)
        return response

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
        self._pending_cancel_future = None
        self._pending_cancel_started_s = None
        self._pending_preflight_futures = []
        self._pending_preflight_started_s = None
        self._clear_pending_path_staging()
        response.success = True
        response.message = (
            f"go home queued via {self._pending_mode}: "
            f"x={goal.pose.pose.position.x:.3f}, y={goal.pose.pose.position.y:.3f}, "
            f"frame={goal.pose.header.frame_id}"
        )
        self._publish_state("queued", response.message)
        return response

    def _stop_all_motion_for_pose_reset(self) -> None:
        self._pending_goal = None
        self._pending_mode = "nav2"
        self._pending_ready_at_s = None
        self._pending_cancel_future = None
        self._pending_cancel_started_s = None
        self._pending_preflight_futures = []
        self._pending_preflight_started_s = None
        self._clear_pending_path_staging()
        self._clear_active_nav2_home_tracking()
        self._finish_local_pose_alignment("save_home_stop", "save-home requested; stopping local pose alignment")
        self._stop_manual_and_missions()
        if self._cancel_client.service_is_ready():
            request = CancelGoal.Request()
            request.goal_info = GoalInfo()
            request.goal_info.stamp = Time(sec=0, nanosec=0)
            self._cancel_client.call_async(request)
        self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
        self._publish_zero_cmd()

    def _on_save_home_result(self, future: Any) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._publish_state("save_home_failed", f"map/odom anchor save-home request failed: {exc}")
            return
        state = "save_home_finished" if bool(result.success) else "save_home_failed"
        self._publish_state(state, str(result.message))

    def _on_dispatch_timer(self) -> None:
        if self._local_align_goal is not None:
            self._tick_local_yaw_alignment()
            return
        if self._active_goal is not None:
            self._tick_nav2_home_progress_watchdog()
        if self._pending_path_final_goal is not None:
            self._tick_pending_path_staging()
        if self._pending_goal is None:
            return
        if self._pending_cancel_future is not None:
            if self._pending_cancel_future.done():
                detail = self._cancel_result_detail(self._pending_cancel_future)
                self._pending_cancel_future = None
                self._pending_cancel_started_s = None
                self._begin_pre_navigation_preflight(
                    f"{detail}; dispatching {self._pending_mode} home goal",
                )
                return
            started_s = self._pending_cancel_started_s or monotonic()
            timeout_s = float(self.get_parameter("cancel_all_timeout_s").value)
            if monotonic() - started_s < timeout_s:
                return
            self._pending_cancel_future = None
            self._pending_cancel_started_s = None
            self._begin_pre_navigation_preflight(
                "timed out waiting for Nav2 cancel-all acknowledgement; "
                f"dispatching {self._pending_mode} home goal",
            )
            return
        if self._pending_preflight_futures:
            if self._pre_navigation_preflight_done():
                self._pending_preflight_futures = []
                self._pending_preflight_started_s = None
                self._begin_pre_navigation_settle(
                    f"pre-navigation services completed; dispatching {self._pending_mode} home goal"
                )
                return
            started_s = self._pending_preflight_started_s or monotonic()
            timeout_s = float(self.get_parameter("pre_navigation_service_timeout_s").value)
            if monotonic() - started_s > timeout_s:
                pending = ", ".join(name for name, future in self._pending_preflight_futures if not future.done())
                self._pending_goal = None
                self._pending_preflight_futures = []
                self._pending_preflight_started_s = None
                self._publish_zero_cmd()
                self._publish_state("rejected", f"pre-navigation services timed out: {pending}")
            return
        if self._pending_ready_at_s is None:
            self._stop_manual_and_missions()
            if self._begin_cancel_active_nav2_goals():
                return
            self._begin_pre_navigation_preflight(
                f"drive re-arm/safety reset requested; dispatching {self._pending_mode} home goal",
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
        if mode == "nav2" and self._should_use_path_staging(goal):
            self._begin_path_staging(goal)
            return
        if not self._nav_client.server_is_ready():
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._publish_state("rejected", "NavigateToPose action server is not ready")
            return
        self._dispatch_nav2_goal(goal, phase="final")

    def _dispatch_nav2_goal(
        self,
        goal: NavigateToPose.Goal,
        *,
        phase: str,
        followup_goal: NavigateToPose.Goal | None = None,
    ) -> None:
        if not self._nav_client.server_is_ready():
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._publish_state("rejected", f"NavigateToPose action server is not ready for {phase} goal")
            return
        self._select_goal_checker(str(self.get_parameter("home_goal_checker_id").value))
        if phase == "stage":
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
        self._active_nav2_home_goal = goal
        self._active_nav2_home_started_s = monotonic()
        current_distance_m = self._distance_to_goal(goal)
        self._active_nav2_home_start_distance_m = current_distance_m
        self._active_nav2_home_best_distance_m = current_distance_m
        self._active_nav2_home_last_yaw_rad = self._latest_pose[2] if self._latest_pose is not None else None
        self._active_nav2_home_last_yaw_progress_s = monotonic()
        self._active_nav2_home_rotate_only_started_s = None
        self._active_nav2_home_distance_growth_started_s = None
        self._active_nav2_home_last_progress_s = monotonic()
        self._active_nav2_home_cancel_future = None
        self._active_nav2_home_phase = phase
        self._active_nav2_home_followup_goal = followup_goal
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)
        self._publish_state(
            "requested",
            f"go home {phase} requested: "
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

    def _should_use_path_staging(self, goal: NavigateToPose.Goal) -> bool:
        if not bool(self.get_parameter("path_staging_enabled").value):
            return False
        distance_m = self._distance_to_goal(goal)
        if distance_m is None:
            return False
        return distance_m >= float(self.get_parameter("path_staging_min_goal_distance_m").value)

    def _begin_path_staging(self, final_goal: NavigateToPose.Goal) -> None:
        if not self._path_client.server_is_ready():
            self._publish_state(
                "planning_stage_unavailable",
                "ComputePathToPose action server is unavailable; dispatching final home goal directly",
            )
            self._dispatch_nav2_goal(final_goal, phase="final")
            return
        self._pending_path_final_goal = final_goal
        self._pending_path_started_s = monotonic()
        request = ComputePathToPose.Goal()
        request.goal = final_goal.pose
        request.goal.header.stamp = self.get_clock().now().to_msg()
        request.planner_id = str(self.get_parameter("path_staging_planner_id").value)
        request.use_start = False
        self._pending_path_goal_future = self._path_client.send_goal_async(request)
        self._pending_path_goal_future.add_done_callback(self._on_path_stage_goal_response)
        self._pending_path_result_future = None
        self._publish_state(
            "planning_stage",
            "computing Nav2 global path before selecting a short vision-safe staging waypoint",
        )

    def _tick_pending_path_staging(self) -> None:
        started_s = self._pending_path_started_s or monotonic()
        if monotonic() - started_s <= float(self.get_parameter("path_staging_timeout_s").value):
            return
        final_goal = self._pending_path_final_goal
        self._clear_pending_path_staging()
        if final_goal is not None:
            self._publish_state(
                "planning_stage_timeout",
                "ComputePathToPose staging timed out; dispatching final home goal directly",
            )
            self._dispatch_nav2_goal(final_goal, phase="final")

    def _clear_pending_path_staging(self) -> None:
        self._pending_path_final_goal = None
        self._pending_path_goal_future = None
        self._pending_path_result_future = None
        self._pending_path_started_s = None

    def _on_path_stage_goal_response(self, future: Any) -> None:
        final_goal = self._pending_path_final_goal
        if final_goal is None:
            return
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._clear_pending_path_staging()
            self._publish_state("planning_stage_failed", f"ComputePathToPose request failed: {exc}; dispatching final goal")
            self._dispatch_nav2_goal(final_goal, phase="final")
            return
        if not goal_handle.accepted:
            self._clear_pending_path_staging()
            self._publish_state("planning_stage_rejected", "ComputePathToPose rejected staging request; dispatching final goal")
            self._dispatch_nav2_goal(final_goal, phase="final")
            return
        self._pending_path_result_future = goal_handle.get_result_async()
        self._pending_path_result_future.add_done_callback(self._on_path_stage_result)

    def _on_path_stage_result(self, future: Any) -> None:
        final_goal = self._pending_path_final_goal
        if final_goal is None:
            return
        self._clear_pending_path_staging()
        try:
            result = future.result()
        except Exception as exc:
            self._publish_state("planning_stage_failed", f"ComputePathToPose result failed: {exc}; dispatching final goal")
            self._dispatch_nav2_goal(final_goal, phase="final")
            return
        nav_result = result.result
        error_code = getattr(nav_result, "error_code", 0)
        path = getattr(nav_result, "path", None)
        poses = list(getattr(path, "poses", []) or [])
        if result.status != GoalStatus.STATUS_SUCCEEDED or error_code not in (None, 0) or len(poses) < 2:
            self._publish_state(
                "planning_stage_failed",
                f"ComputePathToPose returned status={result.status} error_code={error_code}; dispatching final goal",
            )
            self._dispatch_nav2_goal(final_goal, phase="final")
            return
        waypoint = self._select_stage_pose_from_path(poses)
        if waypoint is None:
            self._publish_state(
                "planning_stage_skipped",
                f"global path has {len(poses)} poses but no useful intermediate waypoint; dispatching final goal",
            )
            self._dispatch_nav2_goal(final_goal, phase="final")
            return
        stage_goal, staged_distance_m = waypoint
        self._publish_state(
            "planning_stage_ready",
            f"selected staged waypoint {staged_distance_m:.2f}m along global path: "
            f"x={stage_goal.pose.pose.position.x:.3f}, y={stage_goal.pose.pose.position.y:.3f}",
        )
        self._dispatch_nav2_goal(stage_goal, phase="stage", followup_goal=final_goal)

    def _select_stage_pose_from_path(self, poses: list[PoseStamped]) -> tuple[NavigateToPose.Goal, float] | None:
        path_xy = [(float(pose.pose.position.x), float(pose.pose.position.y)) for pose in poses]
        waypoint = select_path_staging_waypoint(
            path_xy,
            target_distance_m=float(self.get_parameter("path_staging_target_distance_m").value),
            min_distance_m=float(self.get_parameter("path_staging_min_distance_m").value),
            max_distance_m=float(self.get_parameter("path_staging_max_distance_m").value),
            min_remaining_distance_m=float(self.get_parameter("path_staging_min_remaining_distance_m").value),
        )
        if waypoint is None:
            return None
        x_m, y_m, yaw_rad, staged_distance_m = waypoint
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = poses[0].header.frame_id or "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x_m
        goal.pose.pose.position.y = y_m
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = sin(yaw_rad / 2.0)
        goal.pose.pose.orientation.w = cos(yaw_rad / 2.0)
        return goal, staged_distance_m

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

    def _on_nav_cmd(self, msg: Twist) -> None:
        self._latest_nav_cmd = msg
        self._latest_nav_cmd_wall_s = monotonic()

    def _on_safe_cmd(self, msg: Twist) -> None:
        self._latest_safe_cmd = msg
        self._latest_safe_cmd_wall_s = monotonic()

    def _latest_pose_is_fresh(self) -> bool:
        if self._latest_pose is None or self._latest_pose_wall_s is None:
            return False
        return monotonic() - self._latest_pose_wall_s <= float(self.get_parameter("current_pose_timeout_s").value)

    def _distance_to_goal(self, goal: NavigateToPose.Goal) -> float | None:
        if not self._latest_pose_is_fresh() or self._latest_pose is None:
            return None
        return hypot(float(goal.pose.pose.position.x) - self._latest_pose[0], float(goal.pose.pose.position.y) - self._latest_pose[1])

    def _goal_yaw(self, goal: NavigateToPose.Goal) -> float:
        orientation = goal.pose.pose.orientation
        return 2.0 * atan2(float(orientation.z), float(orientation.w))

    def _should_use_local_pose_align(self, goal: NavigateToPose.Goal) -> bool:
        local_pose_enabled = bool(self.get_parameter("local_pose_align_enabled").value)
        local_yaw_enabled = bool(self.get_parameter("local_yaw_align_enabled").value)
        if not (local_pose_enabled or local_yaw_enabled):
            return False
        if not self._latest_pose_is_fresh():
            return False
        assert self._latest_pose is not None
        max_distance_m = float(self.get_parameter("local_pose_align_max_distance_m").value)
        if not local_pose_enabled:
            max_distance_m = float(self.get_parameter("local_yaw_align_xy_tolerance_m").value)
        max_distance_m = max(0.0, max_distance_m)
        return should_use_local_pose_alignment(
            self._latest_pose[0],
            self._latest_pose[1],
            float(goal.pose.pose.position.x),
            float(goal.pose.pose.position.y),
            max_distance_m=max_distance_m,
        )

    def _start_local_pose_alignment(self, goal: NavigateToPose.Goal) -> None:
        if not self._latest_pose_is_fresh() or self._latest_pose is None:
            self._publish_state("failed", "current map pose is stale before local pose alignment")
            return
        self._local_align_goal = goal
        self._local_align_start_pose = self._latest_pose
        self._local_align_started_s = monotonic()
        home_x = float(goal.pose.pose.position.x)
        home_y = float(goal.pose.pose.position.y)
        home_yaw = self._goal_yaw(goal)
        self._local_align_deadline_s = self._local_align_started_s + local_pose_alignment_duration_budget_s(
            self._latest_pose[0],
            self._latest_pose[1],
            self._latest_pose[2],
            home_x,
            home_y,
            home_yaw,
            max_linear_mps=float(self.get_parameter("local_pose_align_max_linear_mps").value),
            max_angular_radps=float(self.get_parameter("local_yaw_align_max_angular_radps").value),
            min_duration_s=float(self.get_parameter("local_pose_align_min_duration_s").value),
            max_duration_s=float(self.get_parameter("local_pose_align_max_duration_s").value),
            margin_s=float(self.get_parameter("local_pose_align_duration_margin_s").value),
        )
        self._local_align_previous_pose = self._latest_pose
        self._local_align_last_progress_error = None
        self._local_align_last_progress_s = self._local_align_started_s
        self._local_align_last_progress_phase = None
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
        deadline_s = self._local_align_deadline_s or (
            now_s + float(self.get_parameter("local_yaw_align_max_duration_s").value)
        )
        if now_s > deadline_s:
            self._finish_local_pose_alignment("failed", "local pose alignment timed out")
            return
        current_x, current_y, current_yaw = self._latest_pose
        start_pose = self._local_align_start_pose
        if start_pose is None:
            self._finish_local_pose_alignment("failed", "local pose alignment has no start pose")
            return
        previous_pose = self._local_align_previous_pose
        pose_jump_m = 0.0
        if previous_pose is not None:
            pose_jump_m = hypot(current_x - previous_pose[0], current_y - previous_pose[1])
        self._local_align_previous_pose = self._latest_pose
        max_pose_jump_m = float(self.get_parameter("local_pose_align_max_pose_jump_m").value)
        if pose_jump_m > max_pose_jump_m:
            self._finish_local_pose_alignment(
                "failed",
                f"local pose alignment exceeded pose jump guard: {pose_jump_m:.3f}m > {max_pose_jump_m:.3f}m",
            )
            return
        travel_from_start_m = hypot(current_x - start_pose[0], current_y - start_pose[1])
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
        self._update_local_pose_progress(progress_error, phase, now_s)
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
            f"travel_from_start_m={travel_from_start_m:.3f} pose_jump_m={pose_jump_m:.3f} "
            f"deadline_remaining_s={max(0.0, deadline_s - now_s):.1f}",
        )

    def _update_local_pose_progress(self, error: float, phase: str, now_s: float) -> None:
        min_progress = float(self.get_parameter("local_yaw_align_min_progress_rad").value)
        if self._local_align_last_progress_error is None or self._local_align_last_progress_phase != phase:
            self._local_align_last_progress_error = abs(error)
            self._local_align_last_progress_s = now_s
            self._local_align_last_progress_phase = phase
            return
        if self._local_align_last_progress_error - abs(error) >= min_progress:
            self._local_align_last_progress_error = abs(error)
            self._local_align_last_progress_s = now_s

    def _finish_local_pose_alignment(self, state: str, detail: str) -> None:
        self._publish_zero_cmd()
        self._local_align_goal = None
        self._local_align_start_pose = None
        self._local_align_started_s = None
        self._local_align_deadline_s = None
        self._local_align_previous_pose = None
        self._local_align_last_progress_error = None
        self._local_align_last_progress_s = None
        self._local_align_last_progress_phase = None
        self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
        self._publish_state(state, detail)

    def _publish_zero_cmd(self) -> None:
        self._cmd_pub.publish(Twist())

    def _stop_manual_and_missions(self) -> None:
        for client in self._stop_clients:
            if not client.service_is_ready():
                continue
            client.call_async(Trigger.Request())

    def _begin_pre_navigation_preflight(self, detail: str) -> None:
        futures = self._prepare_drive_for_navigation()
        if self._pending_goal is None:
            return
        if bool(self.get_parameter("pre_navigation_clear_costmaps").value):
            futures.extend(self._clear_costmaps_for_navigation())
        if futures:
            self._pending_preflight_futures = futures
            self._pending_preflight_started_s = monotonic()
            self._publish_state("preparing", f"{detail}; waiting for pre-navigation services")
            return
        self._begin_pre_navigation_settle(detail)

    def _prepare_drive_for_navigation(self) -> list[tuple[str, Any]]:
        futures: list[tuple[str, Any]] = []
        for service_name, client in self._pre_navigation_clients:
            if not client.service_is_ready():
                self._pending_goal = None
                self._publish_zero_cmd()
                self._publish_state("rejected", f"required pre-navigation service unavailable: {service_name}")
                continue
            futures.append((service_name, client.call_async(Trigger.Request())))
        return futures

    def _clear_costmaps_for_navigation(self) -> list[tuple[str, Any]]:
        futures: list[tuple[str, Any]] = []
        for service_name, client in self._clear_costmap_clients:
            if not client.service_is_ready():
                self._publish_state("pre_navigation_service_unavailable", service_name)
                continue
            futures.append((service_name, client.call_async(ClearEntireCostmap.Request())))
        return futures

    def _pre_navigation_preflight_done(self) -> bool:
        if not all(future.done() for _, future in self._pending_preflight_futures):
            return False
        failed: list[str] = []
        for service_name, future in self._pending_preflight_futures:
            try:
                result = future.result()
            except Exception as exc:
                failed.append(f"{service_name}: {exc}")
                continue
            if hasattr(result, "success") and not bool(result.success):
                failed.append(f"{service_name}: {getattr(result, 'message', 'reported failure')}")
        if failed:
            self._pending_goal = None
            self._pending_preflight_futures = []
            self._pending_preflight_started_s = None
            self._publish_zero_cmd()
            self._publish_state("rejected", "pre-navigation service failure: " + "; ".join(failed))
            return False
        return True

    def _begin_pre_navigation_settle(self, detail: str) -> None:
        settle_s = float(self.get_parameter("pre_navigation_settle_s").value)
        self._pending_ready_at_s = monotonic() + max(0.0, settle_s)
        self._publish_state("preparing", f"{detail} in {settle_s:.2f}s")

    def _begin_cancel_active_nav2_goals(self) -> bool:
        if not bool(self.get_parameter("cancel_all_before_navigation").value):
            return False
        if not self._cancel_client.service_is_ready():
            self._publish_state(
                "preparing",
                "Nav2 cancel service is unavailable; continuing after normal pre-navigation settle",
            )
            return False
        request = CancelGoal.Request()
        request.goal_info = GoalInfo()
        request.goal_info.stamp = Time(sec=0, nanosec=0)
        self._pending_cancel_future = self._cancel_client.call_async(request)
        self._pending_cancel_started_s = monotonic()
        self._publish_state("canceling", "canceling existing Nav2 goals before dispatching saved home goal")
        return True

    def _cancel_result_detail(self, future: Any) -> str:
        try:
            response = future.result()
        except Exception as exc:
            return f"Nav2 cancel-all request failed: {exc}"
        return_code = getattr(response, "return_code", None)
        canceling = getattr(response, "goals_canceling", ())
        return f"Nav2 cancel-all completed return_code={return_code} goals_canceling={len(canceling)}"

    def _on_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._clear_active_nav2_home_tracking()
            self._publish_state("rejected", f"NavigateToPose goal request failed: {exc}")
            return
        if not goal_handle.accepted:
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._clear_active_nav2_home_tracking()
            self._publish_state("rejected", "NavigateToPose rejected saved home goal")
            return
        self._active_goal = goal_handle
        self._publish_state("accepted", "NavigateToPose accepted saved home goal")
        goal_handle.get_result_async().add_done_callback(self._on_goal_result)

    def _tick_nav2_home_progress_watchdog(self) -> None:
        if not bool(self.get_parameter("nav2_home_progress_watchdog_enabled").value):
            return
        if self._active_goal is None or self._active_nav2_home_goal is None:
            return
        if self._active_nav2_home_cancel_future is not None:
            if self._active_nav2_home_cancel_future.done():
                self._active_nav2_home_cancel_future = None
            return
        distance_m = self._distance_to_goal(self._active_nav2_home_goal)
        if distance_m is None:
            self._cancel_active_nav2_home("current map pose is stale during Nav2 home tracking")
            return
        now_s = monotonic()
        best_m = self._active_nav2_home_best_distance_m
        min_progress_m = float(self.get_parameter("nav2_home_min_progress_m").value)
        if best_m is None or best_m - distance_m >= min_progress_m:
            self._active_nav2_home_best_distance_m = distance_m
            self._active_nav2_home_last_progress_s = now_s
            self._active_nav2_home_rotate_only_started_s = None
        if self._latest_pose is not None:
            current_yaw = self._latest_pose[2]
            last_yaw = self._active_nav2_home_last_yaw_rad
            min_yaw_progress = float(self.get_parameter("nav2_home_min_yaw_progress_rad").value)
            if last_yaw is None or abs(normalize_angle(current_yaw - last_yaw)) >= min_yaw_progress:
                self._active_nav2_home_last_yaw_rad = current_yaw
                self._active_nav2_home_last_yaw_progress_s = now_s
        if self._nav2_home_distance_growth_is_sustained(distance_m, now_s):
            start_m = self._active_nav2_home_start_distance_m
            self._cancel_active_nav2_home(
                f"Nav2 home tracking distance growth persisted: distance_m={distance_m:.3f} start_m={start_m:.3f}"
            )
            return
        if self._nav2_home_command_is_blocked():
            self._cancel_active_nav2_home("Nav2 command is not reaching safe drive output")
            return
        if self._nav2_home_command_is_rotate_only():
            if self._active_nav2_home_rotate_only_started_s is None:
                self._active_nav2_home_rotate_only_started_s = now_s
            rotate_timeout_s = float(self.get_parameter("nav2_home_rotate_only_timeout_s").value)
            rotate_stall_since_s = max(
                self._active_nav2_home_rotate_only_started_s,
                self._active_nav2_home_last_yaw_progress_s or self._active_nav2_home_rotate_only_started_s,
            )
            if now_s - rotate_stall_since_s > rotate_timeout_s:
                self._cancel_active_nav2_home(
                    f"Nav2 home tracking stayed rotate-only without yaw progress for {now_s - rotate_stall_since_s:.1f}s; "
                    f"distance_m={distance_m:.3f}"
                )
                return
            return
        self._active_nav2_home_rotate_only_started_s = None
        last_progress_s = max(
            self._active_nav2_home_last_progress_s or self._active_nav2_home_started_s or now_s,
            self._active_nav2_home_last_yaw_progress_s or self._active_nav2_home_started_s or now_s,
        )
        no_progress_timeout_s = float(self.get_parameter("nav2_home_no_progress_timeout_s").value)
        if now_s - last_progress_s > no_progress_timeout_s:
            self._cancel_active_nav2_home(
                f"Nav2 home tracking made no progress for {now_s - last_progress_s:.1f}s; distance_m={distance_m:.3f}"
            )

    def _nav2_home_distance_growth_is_sustained(self, distance_m: float, now_s: float) -> bool:
        if not bool(self.get_parameter("nav2_home_distance_growth_watchdog_enabled").value):
            self._active_nav2_home_distance_growth_started_s = None
            return False
        start_m = self._active_nav2_home_start_distance_m
        if start_m is None:
            self._active_nav2_home_distance_growth_started_s = None
            return False
        max_growth_m = float(self.get_parameter("nav2_home_max_distance_growth_m").value)
        if distance_m <= start_m + max_growth_m:
            self._active_nav2_home_distance_growth_started_s = None
            return False
        if self._active_nav2_home_distance_growth_started_s is None:
            self._active_nav2_home_distance_growth_started_s = now_s
            self._publish_state(
                "monitoring",
                f"Nav2 home distance grew beyond watchdog margin: distance_m={distance_m:.3f} start_m={start_m:.3f}",
            )
            return False
        timeout_s = float(self.get_parameter("nav2_home_distance_growth_timeout_s").value)
        return now_s - self._active_nav2_home_distance_growth_started_s > timeout_s

    def _nav2_home_command_is_rotate_only(self) -> bool:
        cmd = self._latest_nav_cmd
        stamp = self._latest_nav_cmd_wall_s
        if cmd is None or stamp is None or monotonic() - stamp > 0.5:
            return False
        return abs(cmd.linear.x) < 0.015 and abs(cmd.angular.z) >= 0.04

    def _nav2_home_command_is_blocked(self) -> bool:
        nav_cmd = self._latest_nav_cmd
        nav_stamp = self._latest_nav_cmd_wall_s
        safe_cmd = self._latest_safe_cmd
        safe_stamp = self._latest_safe_cmd_wall_s
        now_s = monotonic()
        if nav_cmd is None or nav_stamp is None or monotonic() - nav_stamp > 0.5:
            self._active_nav2_home_passthrough_blocked_started_s = None
            return False
        if abs(nav_cmd.linear.x) < 0.015 and abs(nav_cmd.angular.z) < 0.04:
            self._active_nav2_home_passthrough_blocked_started_s = None
            return False
        if safe_cmd is None or safe_stamp is None:
            return False
        if now_s - safe_stamp > float(self.get_parameter("nav2_home_cmd_passthrough_timeout_s").value):
            return True
        if abs(safe_cmd.linear.x) < 0.015 and abs(safe_cmd.angular.z) < 0.02:
            if self._active_nav2_home_passthrough_blocked_started_s is None:
                self._active_nav2_home_passthrough_blocked_started_s = now_s
            return (
                now_s - self._active_nav2_home_passthrough_blocked_started_s
                > float(self.get_parameter("nav2_home_cmd_passthrough_timeout_s").value)
            )
        self._active_nav2_home_passthrough_blocked_started_s = None
        return False

    def _cancel_active_nav2_home(self, detail: str) -> None:
        self._publish_zero_cmd()
        if self._active_goal is not None:
            self._active_nav2_home_cancel_future = self._active_goal.cancel_goal_async()
        self._active_goal = None
        self._publish_state("failed", detail)

    def _clear_active_nav2_home_tracking(self) -> None:
        self._active_goal = None
        self._active_nav2_home_goal = None
        self._active_nav2_home_started_s = None
        self._active_nav2_home_start_distance_m = None
        self._active_nav2_home_best_distance_m = None
        self._active_nav2_home_last_yaw_rad = None
        self._active_nav2_home_last_yaw_progress_s = None
        self._active_nav2_home_rotate_only_started_s = None
        self._active_nav2_home_distance_growth_started_s = None
        self._active_nav2_home_passthrough_blocked_started_s = None
        self._active_nav2_home_last_progress_s = None
        self._active_nav2_home_cancel_future = None
        self._active_nav2_home_phase = "final"
        self._active_nav2_home_followup_goal = None

    def _on_goal_result(self, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))
            self._clear_active_nav2_home_tracking()
            self._publish_state("failed", f"go home result failed: {exc}")
            return
        phase = self._active_nav2_home_phase
        followup_goal = self._active_nav2_home_followup_goal
        nav_result = result.result
        error_code = getattr(nav_result, "error_code", None)
        error_msg = getattr(nav_result, "error_msg", "")
        succeeded = result.status == GoalStatus.STATUS_SUCCEEDED and error_code in (None, 0)
        self._clear_active_nav2_home_tracking()
        if phase == "stage" and followup_goal is not None and succeeded:
            self._pending_goal = followup_goal
            self._pending_mode = "nav2_final"
            self._pending_ready_at_s = None
            self._pending_cancel_future = None
            self._pending_cancel_started_s = None
            self._pending_preflight_futures = []
            self._pending_preflight_started_s = None
            self._publish_state("stage_finished", "staged waypoint reached; queuing final saved home goal")
            return
        if phase == "stage" and followup_goal is not None and not succeeded:
            self._pending_goal = followup_goal
            self._pending_mode = "nav2_final"
            self._pending_ready_at_s = None
            self._pending_cancel_future = None
            self._pending_cancel_started_s = None
            self._pending_preflight_futures = []
            self._pending_preflight_started_s = None
            self._publish_state(
                "stage_failed",
                f"staged waypoint failed status={result.status} error_code={error_code}; trying final saved home goal once",
            )
            return
        state = "finished" if succeeded else "failed"
        self._publish_state(
            state,
            f"go home {phase} completed with status={result.status} error_code={error_code} error_msg={error_msg!r}",
        )
        self._select_goal_checker(str(self.get_parameter("default_goal_checker_id").value))

    def _publish_state(self, state: str, detail: str) -> None:
        if state in {
            "queued",
            "preparing",
            "canceling",
            "local_yaw_align_started",
            "local_yaw_align_active",
            "local_pose_align_started",
            "local_pose_align_active",
            "requested",
            "accepted",
            "planning_stage",
            "planning_stage_ready",
            "planning_stage_skipped",
            "planning_stage_failed",
            "planning_stage_rejected",
            "planning_stage_timeout",
            "planning_stage_unavailable",
            "stage_finished",
            "stage_failed",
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
