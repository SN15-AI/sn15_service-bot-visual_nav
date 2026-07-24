from __future__ import annotations

from dataclasses import asdict
import json
from time import monotonic
from typing import Any

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_patrol.patrol_mission_core import (
    PATROL_MODE_RETURN_HOME,
    PATROL_MODE_TABLE_COUNTER,
    PatrolMissionConfig,
    PatrolRoute,
    PatrolWaypoint,
    load_patrol_route,
    table_counter_trip_waypoints,
    yaw_to_quaternion_z_w,
)


class PatrolMissionNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_patrol_mission")
        self._declare_parameters()
        self.config = self._read_config()
        self.config.validate()
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._start_srv = self.create_service(Trigger, "~/start", self._on_start)
        self._stop_srv = self.create_service(Trigger, "~/stop", self._on_stop)
        self._reload_srv = self.create_service(Trigger, "~/reload", self._on_reload)
        self._go_to_sub = self.create_subscription(String, "/sn15_patrol_mission/go_to", self._on_go_to, 10)
        self._client = ActionClient(self, NavigateToPose, self.config.action_server)
        self._goal_handle: Any | None = None
        self._route: PatrolRoute | None = None
        self._active = False
        self._mission_behavior = "idle"
        self._waypoint_index = 0
        self._loop_count = 0
        self._goal_token = 0
        self._resume_patrol_after_service = False
        self._auto_start_done = False
        self._last_vslam_health_s: float | None = None
        self._vslam_ready = False
        self._last_vslam_reason = "VSLAM gate has not published"
        self._last_supervisor_state_s: float | None = None
        self._supervisor_ready = False
        self._last_supervisor_reason = "navigation supervisor has not published"
        self._goal_started_s: float | None = None
        self._wait_timer: rclpy.timer.Timer | None = None
        self._retry_timer: rclpy.timer.Timer | None = None
        self._current_wait_at_waypoint_s = self.config.wait_at_waypoint_s
        self._wait_started_s: float | None = None
        self._wait_until_s: float | None = None
        self._waiting_waypoint: PatrolWaypoint | None = None
        self._goal_retry_count = 0
        self._status_timer = self.create_timer(1.0, self._publish_periodic_state)
        self._auto_timer = self.create_timer(max(self.config.auto_start_delay_s, 0.1), self._on_auto_start)
        self._watchdog_timer = self.create_timer(0.5, self._on_watchdog)
        self._health_sub = self.create_subscription(String, self.config.vslam_health_topic, self._on_vslam_health, 10)
        supervisor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._supervisor_sub = self.create_subscription(String, self.config.navigation_supervisor_topic, self._on_supervisor_state, supervisor_qos)
        self._reload_route()
        self._publish_state("ready", detail="patrol mission node started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("enabled", False)
        self.declare_parameter("patrol_confirm", "")
        self.declare_parameter("points_path", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("behavior_tree", "")
        self.declare_parameter("server_timeout_s", 10.0)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("auto_start_delay_s", 3.0)
        self.declare_parameter("wait_at_waypoint_s", 1.0)
        self.declare_parameter("named_destination_wait_s", 30.0)
        self.declare_parameter("goal_timeout_s", 0.0)
        self.declare_parameter("retry_failed_goals", True)
        self.declare_parameter("failed_goal_retry_delay_s", 2.0)
        self.declare_parameter("loop", True)
        self.declare_parameter("require_vslam_ready", True)
        self.declare_parameter("vslam_health_topic", "/sn15_vslam_gate/health")
        self.declare_parameter("vslam_health_timeout_s", 2.0)
        self.declare_parameter("require_navigation_supervisor_ready", True)
        self.declare_parameter("navigation_supervisor_topic", "/sn15_navigation_supervisor/state")
        self.declare_parameter("navigation_supervisor_timeout_s", 2.0)

    def _read_config(self) -> PatrolMissionConfig:
        return PatrolMissionConfig(
            enabled=bool(self.get_parameter("enabled").value),
            patrol_confirm=str(self.get_parameter("patrol_confirm").value),
            points_path=str(self.get_parameter("points_path").value),
            frame_id=str(self.get_parameter("frame_id").value),
            action_server=str(self.get_parameter("action_server").value),
            behavior_tree=str(self.get_parameter("behavior_tree").value),
            server_timeout_s=float(self.get_parameter("server_timeout_s").value),
            auto_start=bool(self.get_parameter("auto_start").value),
            auto_start_delay_s=float(self.get_parameter("auto_start_delay_s").value),
            wait_at_waypoint_s=float(self.get_parameter("wait_at_waypoint_s").value),
            named_destination_wait_s=float(self.get_parameter("named_destination_wait_s").value),
            goal_timeout_s=float(self.get_parameter("goal_timeout_s").value),
            retry_failed_goals=bool(self.get_parameter("retry_failed_goals").value),
            failed_goal_retry_delay_s=float(self.get_parameter("failed_goal_retry_delay_s").value),
            loop=bool(self.get_parameter("loop").value),
            require_vslam_ready=bool(self.get_parameter("require_vslam_ready").value),
            vslam_health_topic=str(self.get_parameter("vslam_health_topic").value),
            vslam_health_timeout_s=float(self.get_parameter("vslam_health_timeout_s").value),
            require_navigation_supervisor_ready=bool(self.get_parameter("require_navigation_supervisor_ready").value),
            navigation_supervisor_topic=str(self.get_parameter("navigation_supervisor_topic").value),
            navigation_supervisor_timeout_s=float(self.get_parameter("navigation_supervisor_timeout_s").value),
        )

    def _reload_route(self) -> None:
        self._route = load_patrol_route(
            self.config.points_path,
            default_frame_id=self.config.frame_id,
            default_loop=self.config.loop,
        )

    def _on_vslam_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._vslam_ready = False
            self._last_vslam_reason = "invalid VSLAM health JSON"
            self._last_vslam_health_s = monotonic()
            return
        self._vslam_ready = bool(payload.get("ready", False))
        self._last_vslam_reason = str(payload.get("reason", ""))
        self._last_vslam_health_s = monotonic()

    def _on_supervisor_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._supervisor_ready = False
            self._last_supervisor_reason = "invalid navigation supervisor JSON"
            self._last_supervisor_state_s = monotonic()
            return
        self._supervisor_ready = bool(payload.get("ready", False))
        self._last_supervisor_reason = str(payload.get("reason", ""))
        self._last_supervisor_state_s = monotonic()

    def _on_auto_start(self) -> None:
        if self._auto_start_done or not self.config.auto_start:
            return
        self._auto_start_done = True
        self._start_patrol(source="auto_start")

    def _on_start(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok, message = self._start_patrol(source="service")
        response.success = ok
        response.message = message
        return response

    def _on_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok, message = self._stop_patrol("service")
        response.success = ok
        response.message = message
        return response

    def _on_reload(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self._active:
            response.success = False
            response.message = "stop patrol before reloading points"
            return response
        try:
            self._reload_route()
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            self._publish_state("reload_failed", detail=str(exc))
            response.success = False
            response.message = str(exc)
            return response
        response.success = True
        response.message = "patrol points reloaded"
        self._publish_state("reloaded", route=self._route_payload())
        return response

    def _on_go_to(self, msg: String) -> None:
        target_name = msg.data.strip()
        if not target_name:
            self._publish_state("rejected", detail="empty destination name")
            return
        command = target_name.lower().replace("-", "_")
        if command in ("patrol", "start_patrol", "start"):
            ok, message = self._start_patrol(source="go_to_topic")
            if not ok:
                self.get_logger().warn(message)
            return
        if command in ("stop", "stop_patrol", "cancel"):
            ok, message = self._stop_patrol("go_to_topic")
            if not ok:
                self.get_logger().warn(message)
            return
        ok, message = self._request_named_destination(target_name, source="go_to_topic")
        if not ok:
            self.get_logger().warn(message)

    def _start_patrol(self, source: str) -> tuple[bool, str]:
        if not self.config.enabled:
            self._publish_state("rejected", detail="patrol mission is not enabled")
            return False, "patrol mission is not enabled"
        if self._active:
            return False, "patrol already active"
        readiness_error = self._readiness_error()
        if readiness_error:
            self._publish_state("rejected", detail=readiness_error)
            return False, readiness_error
        try:
            self._reload_route()
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            self._publish_state("rejected", detail=f"failed to load patrol points: {exc}")
            return False, str(exc)
        if not self._client.wait_for_server(timeout_sec=self.config.server_timeout_s):
            detail = f"action server unavailable: {self.config.action_server}"
            self._publish_state("rejected", detail=detail)
            return False, detail
        self._route = self._continuous_patrol_route(self._route)
        self._active = True
        self._mission_behavior = "patrol"
        self._waypoint_index = 0
        self._loop_count = 0
        self._resume_patrol_after_service = False
        self._current_wait_at_waypoint_s = self.config.wait_at_waypoint_s
        self._goal_retry_count = 0
        self._destroy_retry_timer()
        self._publish_state("starting", detail=source, route=self._route_payload())
        self._send_current_goal()
        return True, "patrol started"

    def _request_named_destination(self, target_name: str, source: str) -> tuple[bool, str]:
        if self._active and self._mission_behavior == "patrol":
            self._resume_patrol_after_service = True
            return self._interrupt_for_named_destination(target_name, source)
        return self._start_named_destination(target_name, source)

    def _interrupt_for_named_destination(self, target_name: str, source: str) -> tuple[bool, str]:
        self._active = False
        self._mission_behavior = "interrupting_patrol"
        self._destroy_wait_timer()
        self._goal_token += 1
        goal_handle = self._goal_handle
        self._goal_handle = None
        self._publish_state("interrupting_patrol", detail=source, target=target_name)
        if goal_handle is not None:
            cancel_future = goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda _future: self._start_named_destination(target_name, source)
            )
            return True, f"interrupting patrol for named destination: {target_name}"
        self._start_named_destination(target_name, source)
        return True, f"started named destination: {target_name}"

    def _start_named_destination(self, target_name: str, source: str) -> tuple[bool, str]:
        if not self.config.enabled:
            self._publish_state("rejected", detail="patrol mission is not enabled")
            return False, "patrol mission is not enabled"
        if self._active:
            return False, "patrol already active"
        readiness_error = self._readiness_error()
        if readiness_error:
            self._publish_state("rejected", detail=readiness_error)
            return False, readiness_error
        try:
            route = load_patrol_route(
                self.config.points_path,
                default_frame_id=self.config.frame_id,
                default_loop=self.config.loop,
            )
            trip_route = self._named_service_route(route, target_name)
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            detail = f"failed to load named destination '{target_name}': {exc}"
            self._publish_state("rejected", detail=detail)
            return False, detail
        if not self._client.wait_for_server(timeout_sec=self.config.server_timeout_s):
            detail = f"action server unavailable: {self.config.action_server}"
            self._publish_state("rejected", detail=detail)
            return False, detail
        self._route = trip_route
        self._active = True
        self._mission_behavior = "service"
        self._waypoint_index = 0
        self._loop_count = 0
        self._current_wait_at_waypoint_s = self.config.named_destination_wait_s
        self._goal_retry_count = 0
        self._destroy_retry_timer()
        self._publish_state("starting_named_destination", detail=source, target=target_name, route=self._route_payload())
        self._send_current_goal()
        return True, f"started named destination: {target_name}"

    def _continuous_patrol_route(self, route: PatrolRoute | None) -> PatrolRoute | None:
        if route is None:
            return None
        return PatrolRoute(
            frame_id=route.frame_id,
            loop=True,
            waypoints=route.waypoints,
            mode=route.mode,
            home_waypoint_name=route.home_waypoint_name,
            counter_waypoint_name=route.counter_waypoint_name,
        )

    def _named_service_route(self, route: PatrolRoute, target_name: str) -> PatrolRoute:
        if route.mode == PATROL_MODE_RETURN_HOME:
            return self._named_return_home_route(route, target_name)
        if route.mode == PATROL_MODE_TABLE_COUNTER:
            return self._named_table_counter_route(route, target_name)
        raise ValueError("named destination commands require mode=return_home or mode=table_counter")

    def _named_return_home_route(self, route: PatrolRoute, target_name: str) -> PatrolRoute:
        if not route.home_waypoint_name:
            raise ValueError("named destination commands require home=<name>")
        home = self._unique_waypoint_by_name(route, route.home_waypoint_name)
        target = self._unique_waypoint_by_name(route, target_name)
        if target.name == home.name:
            waypoints = (home,)
        else:
            waypoints = (target, home)
        return PatrolRoute(
            frame_id=route.frame_id,
            loop=False,
            waypoints=waypoints,
            mode=PATROL_MODE_RETURN_HOME,
            home_waypoint_name=home.name,
        )

    def _named_table_counter_route(self, route: PatrolRoute, target_name: str) -> PatrolRoute:
        waypoints = table_counter_trip_waypoints(route, target_name)
        return PatrolRoute(
            frame_id=route.frame_id,
            loop=False,
            waypoints=waypoints,
            mode=PATROL_MODE_TABLE_COUNTER,
            home_waypoint_name=route.home_waypoint_name,
            counter_waypoint_name=route.counter_waypoint_name,
        )

    def _unique_waypoint_by_name(self, route: PatrolRoute, name: str) -> PatrolWaypoint:
        requested = name.strip()
        matches: dict[str, PatrolWaypoint] = {}
        for waypoint in route.waypoints:
            matches.setdefault(waypoint.name, waypoint)
        if requested not in matches and requested == "table" and "table1" in matches:
            requested = "table1"
        elif requested not in matches and requested == "table1" and "table" in matches:
            requested = "table"
        if requested not in matches:
            available = ", ".join(sorted(matches)) or "none"
            raise ValueError(f"unknown waypoint '{name}'. available: {available}")
        return matches[requested]

    def _readiness_error(self) -> str | None:
        if self.config.require_vslam_ready:
            if self._last_vslam_health_s is None:
                return "VSLAM gate has not published health"
            health_age_s = monotonic() - self._last_vslam_health_s
            if health_age_s > self.config.vslam_health_timeout_s:
                return f"VSLAM gate health is stale: {health_age_s:.3f}s"
            if not self._vslam_ready:
                return f"VSLAM gate is not ready: {self._last_vslam_reason}"
        if self.config.require_navigation_supervisor_ready:
            if self._last_supervisor_state_s is None:
                return "navigation supervisor has not published"
            state_age_s = monotonic() - self._last_supervisor_state_s
            if state_age_s > self.config.navigation_supervisor_timeout_s:
                return f"navigation supervisor state is stale: {state_age_s:.3f}s"
            if not self._supervisor_ready:
                return f"navigation supervisor is not ready: {self._last_supervisor_reason}"
        return None

    def _stop_patrol(self, source: str) -> tuple[bool, str]:
        if not self._active and self._goal_handle is None:
            self._publish_state("idle", detail=f"stop requested by {source}; no active patrol")
            return False, "no active patrol"
        self._active = False
        self._mission_behavior = "idle"
        self._resume_patrol_after_service = False
        self._goal_token += 1
        self._destroy_wait_timer()
        self._destroy_retry_timer()
        if self._goal_handle is not None:
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(lambda future: self._publish_state("cancel_requested", detail=str(future.result())))
        self._publish_state("stopping", detail=source)
        return True, "patrol stop requested"

    def _send_current_goal(self) -> None:
        if not self._active or self._route is None:
            return
        if self._waypoint_index >= len(self._route.waypoints):
            if not self._route.loop:
                self._active = False
                self._goal_handle = None
                finished_behavior = self._mission_behavior
                self._mission_behavior = "idle"
                self._goal_retry_count = 0
                self._publish_state("finished", loop_count=self._loop_count)
                if finished_behavior == "service" and self._resume_patrol_after_service:
                    self._resume_patrol_after_service = False
                    self._start_patrol(source="service_complete_resume")
                return
            self._waypoint_index = 0
            self._loop_count += 1
        waypoint = self._route.waypoints[self._waypoint_index]
        self._destroy_retry_timer()
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._pose_stamped(waypoint)
        if self.config.behavior_tree:
            goal_msg.behavior_tree = self.config.behavior_tree
        self._goal_started_s = monotonic()
        self._goal_token += 1
        goal_token = self._goal_token
        self._publish_state("sending_goal", waypoint=asdict(waypoint), goal_token=goal_token)
        future = self._client.send_goal_async(goal_msg, feedback_callback=self._on_feedback)
        future.add_done_callback(lambda done_future: self._on_goal_response(done_future, goal_token))

    def _pose_stamped(self, waypoint: PatrolWaypoint) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self._route.frame_id if self._route is not None else self.config.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = waypoint.x_m
        msg.pose.position.y = waypoint.y_m
        qz, qw = yaw_to_quaternion_z_w(waypoint.yaw_rad)
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def _on_goal_response(self, future, goal_token: int) -> None:
        if not self._active or goal_token != self._goal_token:
            return
        self._goal_handle = future.result()
        if self._goal_handle is None or not self._goal_handle.accepted:
            if self._schedule_failed_goal_retry(status=0, detail="Nav2 rejected patrol goal"):
                return
            self._active = False
            self._mission_behavior = "idle"
            self._publish_state("rejected", detail="Nav2 rejected patrol goal")
            return
        self._publish_state("accepted", detail="Nav2 accepted patrol waypoint")
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(lambda done_future: self._on_result(done_future, goal_token))

    def _on_feedback(self, feedback_msg) -> None:
        if not self._active:
            return
        feedback = feedback_msg.feedback
        self._publish_state(
            "feedback",
            distance_remaining=float(feedback.distance_remaining),
            recoveries=int(feedback.number_of_recoveries),
        )

    def _on_result(self, future, goal_token: int) -> None:
        if goal_token != self._goal_token:
            return
        result = future.result()
        self._goal_handle = None
        self._goal_started_s = None
        if not self._active:
            self._publish_state("stopped", status=int(result.status))
            return
        if int(result.status) != 4:
            if self._schedule_failed_goal_retry(status=int(result.status), detail="Nav2 patrol goal failed"):
                return
            self._active = False
            self._mission_behavior = "idle"
            self._publish_state("failed", status=int(result.status))
            return
        self._goal_retry_count = 0
        reached_waypoint = None
        if self._route is not None and 0 <= self._waypoint_index < len(self._route.waypoints):
            reached_waypoint = self._route.waypoints[self._waypoint_index]
        self._publish_state(
            "waypoint_reached",
            status=int(result.status),
            waypoint=asdict(reached_waypoint) if reached_waypoint is not None else None,
        )
        self._waypoint_index += 1
        if self._route is not None and not self._route.loop and self._waypoint_index >= len(self._route.waypoints):
            self._send_current_goal()
            return
        self._schedule_next_goal(reached_waypoint)

    def _schedule_next_goal(self, reached_waypoint: PatrolWaypoint | None = None) -> None:
        self._destroy_wait_timer()
        self._destroy_retry_timer()
        if self._current_wait_at_waypoint_s <= 0.0:
            self._send_current_goal()
            return
        now_s = monotonic()
        self._wait_started_s = now_s
        self._wait_until_s = now_s + self._current_wait_at_waypoint_s
        self._waiting_waypoint = reached_waypoint
        self._publish_state(
            "waiting_at_waypoint",
            wait_s=self._current_wait_at_waypoint_s,
            wait_remaining_s=self._wait_remaining_s(),
            waypoint=asdict(reached_waypoint) if reached_waypoint is not None else None,
        )
        self._wait_timer = self.create_timer(self._current_wait_at_waypoint_s, self._on_wait_complete)

    def _on_wait_complete(self) -> None:
        self._destroy_wait_timer()
        self._send_current_goal()

    def _schedule_failed_goal_retry(self, *, status: int, detail: str) -> bool:
        if not self._active or self._route is None or not self.config.retry_failed_goals:
            return False
        self._goal_retry_count += 1
        self._publish_state(
            "retrying_goal",
            detail=detail,
            status=status,
            retry_count=self._goal_retry_count,
            retry_delay_s=self.config.failed_goal_retry_delay_s,
        )
        self._destroy_retry_timer()
        if self.config.failed_goal_retry_delay_s <= 0.0:
            self._send_current_goal()
            return True
        self._retry_timer = self.create_timer(self.config.failed_goal_retry_delay_s, self._on_retry_complete)
        return True

    def _on_retry_complete(self) -> None:
        self._destroy_retry_timer()
        self._send_current_goal()

    def _destroy_retry_timer(self) -> None:
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self.destroy_timer(self._retry_timer)
            self._retry_timer = None

    def _destroy_wait_timer(self) -> None:
        if self._wait_timer is not None:
            self._wait_timer.cancel()
            self.destroy_timer(self._wait_timer)
            self._wait_timer = None
        self._wait_started_s = None
        self._wait_until_s = None
        self._waiting_waypoint = None

    def _wait_remaining_s(self) -> float:
        if self._wait_until_s is None:
            return 0.0
        return max(0.0, self._wait_until_s - monotonic())

    def _on_watchdog(self) -> None:
        if not self._active or self._goal_handle is None or self.config.goal_timeout_s <= 0.0 or self._goal_started_s is None:
            return
        elapsed_s = monotonic() - self._goal_started_s
        if elapsed_s <= self.config.goal_timeout_s:
            return
        self._active = False
        cancel_future = self._goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(lambda future: self._publish_state("goal_timeout_cancel_requested", detail=str(future.result())))
        self._publish_state("failed", detail=f"goal timed out after {elapsed_s:.1f}s")

    def _publish_periodic_state(self) -> None:
        if self._active:
            if self._wait_timer is not None:
                self._publish_state(
                    "waiting_at_waypoint",
                    wait_s=self._current_wait_at_waypoint_s,
                    wait_remaining_s=self._wait_remaining_s(),
                    waypoint=asdict(self._waiting_waypoint) if self._waiting_waypoint is not None else None,
                )
                return
            self._publish_state("active")
            return
        self._publish_state("idle")

    def _route_payload(self) -> dict[str, object] | None:
        if self._route is None:
            return None
        return {
            "frame_id": self._route.frame_id,
            "loop": self._route.loop,
            "mode": self._route.mode,
            "home_waypoint_name": self._route.home_waypoint_name,
            "counter_waypoint_name": self._route.counter_waypoint_name,
            "waypoints": [asdict(waypoint) for waypoint in self._route.waypoints],
        }

    def _publish_state(self, state: str, **fields: object) -> None:
        waypoint = None
        if self._route is not None and 0 <= self._waypoint_index < len(self._route.waypoints):
            waypoint = asdict(self._route.waypoints[self._waypoint_index])
        payload = {
            "state": state,
            "active": self._active,
            "waypoint_index": self._waypoint_index,
            "loop_count": self._loop_count,
            "current_waypoint": waypoint,
            "config": {
                "enabled": self.config.enabled,
                "points_path": self.config.points_path,
                "frame_id": self.config.frame_id,
                "action_server": self.config.action_server,
                "behavior_tree": self.config.behavior_tree,
                "loop": self.config.loop,
                "wait_at_waypoint_s": self.config.wait_at_waypoint_s,
                "named_destination_wait_s": self.config.named_destination_wait_s,
                "retry_failed_goals": self.config.retry_failed_goals,
                "failed_goal_retry_delay_s": self.config.failed_goal_retry_delay_s,
                "goal_retry_count": self._goal_retry_count,
                "route_mode": self._route.mode if self._route is not None else "",
                "mission_behavior": self._mission_behavior,
                "resume_patrol_after_service": self._resume_patrol_after_service,
                "home_waypoint_name": self._route.home_waypoint_name if self._route is not None else "",
                "counter_waypoint_name": self._route.counter_waypoint_name if self._route is not None else "",
            },
            **fields,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PatrolMissionNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
