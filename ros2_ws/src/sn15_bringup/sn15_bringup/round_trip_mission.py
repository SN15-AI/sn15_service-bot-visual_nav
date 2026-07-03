from __future__ import annotations

from dataclasses import asdict
import json
from math import atan2
from time import monotonic
from typing import Any

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap as Nav2Costmap
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_bringup.mission_core import (
    Costmap2D,
    Pose2DGoal,
    RectangularFootprint,
    RoundTripMissionConfig,
    explain_corridor_clearance,
    mission_waypoints,
    relative_round_trip_waypoints,
    yaw_to_quaternion_z_w,
)


class RoundTripMissionNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_round_trip_mission")
        self._declare_parameters()
        self.config = self._read_config()
        self.config.validate()
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._start_srv = self.create_service(Trigger, "~/start", self._on_start)
        self._cancel_srv = self.create_service(Trigger, "~/cancel", self._on_cancel)
        self._client = ActionClient(self, NavigateToPose, self.config.action_server)
        self._goal_handle: Any | None = None
        self._vslam_ready = False
        self._last_vslam_health_s: float | None = None
        self._last_vslam_health_reason = "no health received"
        self._latest_pose: Pose2DGoal | None = None
        self._latest_pose_wall_s: float | None = None
        self._latest_costmap: Costmap2D | None = None
        self._latest_costmap_wall_s: float | None = None
        self._latest_local_costmap: Costmap2D | None = None
        self._latest_local_costmap_wall_s: float | None = None
        self._supervisor_ready = False
        self._last_supervisor_state_s: float | None = None
        self._last_supervisor_reason = "navigation supervisor has not published"
        self._waypoints: tuple[Pose2DGoal, ...] = ()
        self._leg_index = 0
        self._active = False
        self._auto_start_done = False
        self._auto_timer = self.create_timer(max(self.config.auto_start_delay_s, 0.1), self._on_auto_start)
        self._health_sub = self.create_subscription(String, "/sn15_vslam_gate/health", self._on_vslam_health, 10)
        self._odom_sub = self.create_subscription(Odometry, "/sn15_vslam_gate/odometry", self._on_odometry, 20)
        costmap_volatile_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        costmap_transient_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._costmap_sub = self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, costmap_volatile_qos)
        self._costmap_transient_sub = self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, costmap_transient_qos)
        self._costmap_raw_sub = self.create_subscription(Nav2Costmap, "/global_costmap/costmap_raw", self._on_nav2_costmap, costmap_transient_qos)
        self._local_costmap_raw_sub = self.create_subscription(Nav2Costmap, "/local_costmap/costmap_raw", self._on_nav2_local_costmap, costmap_transient_qos)
        supervisor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._supervisor_sub = self.create_subscription(String, "/sn15_navigation_supervisor/state", self._on_supervisor_state, supervisor_qos)
        self._publish_state("ready", detail="mission node started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("enabled", False)
        self.declare_parameter("mission_confirm", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("home_x_m", 0.0)
        self.declare_parameter("home_y_m", 0.0)
        self.declare_parameter("home_yaw_rad", 0.0)
        self.declare_parameter("goal_x_m", 0.5)
        self.declare_parameter("goal_y_m", 0.0)
        self.declare_parameter("goal_yaw_rad", 0.0)
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("server_timeout_s", 5.0)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("auto_start_delay_s", 3.0)
        self.declare_parameter("require_vslam_ready", True)
        self.declare_parameter("vslam_health_timeout_s", 2.0)
        self.declare_parameter("use_current_pose_as_home", True)
        self.declare_parameter("current_pose_timeout_s", 1.0)
        self.declare_parameter("require_costmap_goal_clear", True)
        self.declare_parameter("costmap_timeout_s", 1.0)
        self.declare_parameter("costmap_goal_sample_radius_m", 0.15)
        self.declare_parameter("min_forward_goal_distance_m", 0.20)
        self.declare_parameter("forward_goal_search_step_m", 0.05)
        self.declare_parameter("lethal_cost_threshold", 253)
        self.declare_parameter("allow_unknown_costmap_goal", False)
        self.declare_parameter("footprint_half_length_m", 0.275)
        self.declare_parameter("footprint_half_width_m", 0.210)
        self.declare_parameter("footprint_padding_m", 0.02)
        self.declare_parameter("corridor_check_step_m", 0.05)
        self.declare_parameter("require_local_costmap_goal_clear", True)
        self.declare_parameter("require_navigation_supervisor_ready", True)
        self.declare_parameter("navigation_supervisor_timeout_s", 1.0)

    def _read_config(self) -> RoundTripMissionConfig:
        return RoundTripMissionConfig(
            enabled=bool(self.get_parameter("enabled").value),
            mission_confirm=str(self.get_parameter("mission_confirm").value),
            frame_id=str(self.get_parameter("frame_id").value),
            home=Pose2DGoal(
                float(self.get_parameter("home_x_m").value),
                float(self.get_parameter("home_y_m").value),
                float(self.get_parameter("home_yaw_rad").value),
            ),
            goal=Pose2DGoal(
                float(self.get_parameter("goal_x_m").value),
                float(self.get_parameter("goal_y_m").value),
                float(self.get_parameter("goal_yaw_rad").value),
            ),
            action_server=str(self.get_parameter("action_server").value),
            server_timeout_s=float(self.get_parameter("server_timeout_s").value),
            auto_start=bool(self.get_parameter("auto_start").value),
            auto_start_delay_s=float(self.get_parameter("auto_start_delay_s").value),
            require_vslam_ready=bool(self.get_parameter("require_vslam_ready").value),
            vslam_health_timeout_s=float(self.get_parameter("vslam_health_timeout_s").value),
            use_current_pose_as_home=bool(self.get_parameter("use_current_pose_as_home").value),
            current_pose_timeout_s=float(self.get_parameter("current_pose_timeout_s").value),
            require_costmap_goal_clear=bool(self.get_parameter("require_costmap_goal_clear").value),
            costmap_timeout_s=float(self.get_parameter("costmap_timeout_s").value),
            costmap_goal_sample_radius_m=float(self.get_parameter("costmap_goal_sample_radius_m").value),
            min_forward_goal_distance_m=float(self.get_parameter("min_forward_goal_distance_m").value),
            forward_goal_search_step_m=float(self.get_parameter("forward_goal_search_step_m").value),
            lethal_cost_threshold=int(self.get_parameter("lethal_cost_threshold").value),
            allow_unknown_costmap_goal=bool(self.get_parameter("allow_unknown_costmap_goal").value),
            footprint_half_length_m=float(self.get_parameter("footprint_half_length_m").value),
            footprint_half_width_m=float(self.get_parameter("footprint_half_width_m").value),
            footprint_padding_m=float(self.get_parameter("footprint_padding_m").value),
            corridor_check_step_m=float(self.get_parameter("corridor_check_step_m").value),
        )

    def _on_vslam_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._vslam_ready = False
            self._last_vslam_health_reason = "invalid health JSON"
            self._last_vslam_health_s = monotonic()
            return
        self._vslam_ready = bool(payload.get("ready", False))
        self._last_vslam_health_reason = str(payload.get("reason", ""))
        self._last_vslam_health_s = monotonic()

    def _on_odometry(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        yaw = _yaw_from_quaternion(
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )
        self._latest_pose = Pose2DGoal(float(pose.position.x), float(pose.position.y), yaw)
        self._latest_pose_wall_s = monotonic()

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        self._latest_costmap = Costmap2D(
            width=int(msg.info.width),
            height=int(msg.info.height),
            resolution_m=float(msg.info.resolution),
            origin_x_m=float(msg.info.origin.position.x),
            origin_y_m=float(msg.info.origin.position.y),
            data=tuple(int(value) for value in msg.data),
        )
        self._latest_costmap_wall_s = monotonic()

    def _on_nav2_costmap(self, msg: Nav2Costmap) -> None:
        self._latest_costmap = Costmap2D(
            width=int(msg.metadata.size_x),
            height=int(msg.metadata.size_y),
            resolution_m=float(msg.metadata.resolution),
            origin_x_m=float(msg.metadata.origin.position.x),
            origin_y_m=float(msg.metadata.origin.position.y),
            data=tuple(int(value) for value in msg.data),
        )
        self._latest_costmap_wall_s = monotonic()

    def _on_nav2_local_costmap(self, msg: Nav2Costmap) -> None:
        self._latest_local_costmap = Costmap2D(
            width=int(msg.metadata.size_x),
            height=int(msg.metadata.size_y),
            resolution_m=float(msg.metadata.resolution),
            origin_x_m=float(msg.metadata.origin.position.x),
            origin_y_m=float(msg.metadata.origin.position.y),
            data=tuple(int(value) for value in msg.data),
        )
        self._latest_local_costmap_wall_s = monotonic()

    def _on_supervisor_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._supervisor_ready = False
            self._last_supervisor_reason = "navigation supervisor published invalid JSON"
            self._last_supervisor_state_s = monotonic()
            return
        self._supervisor_ready = bool(payload.get("ready", False))
        self._last_supervisor_reason = str(payload.get("reason", ""))
        self._last_supervisor_state_s = monotonic()

    def _on_auto_start(self) -> None:
        if self._auto_start_done or not self.config.auto_start:
            return
        self._auto_start_done = True
        self._start_mission(source="auto_start")

    def _on_start(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        ok, message = self._start_mission(source="service")
        response.success = ok
        response.message = message
        return response

    def _on_cancel(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self._goal_handle is None or not self._active:
            response.success = False
            response.message = "no active mission"
            return response
        cancel_future = self._goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(lambda future: self._publish_state("cancel_requested", detail=str(future.result())))
        response.success = True
        response.message = "cancel requested"
        return response

    def _start_mission(self, source: str) -> tuple[bool, str]:
        if not self.config.enabled:
            self._publish_state("rejected", detail="mission node is not enabled")
            return False, "mission node is not enabled"
        if self._active:
            return False, "mission already active"
        if self.config.require_vslam_ready:
            if self._last_vslam_health_s is None:
                self._publish_state("rejected", detail="VSLAM gate has not published health")
                return False, "VSLAM gate has not published health"
            health_age_s = monotonic() - self._last_vslam_health_s
            if health_age_s > self.config.vslam_health_timeout_s:
                detail = f"VSLAM gate health is stale: {health_age_s:.3f}s"
                self._publish_state("rejected", detail=detail)
                return False, detail
            if not self._vslam_ready:
                detail = f"VSLAM gate is not ready: {self._last_vslam_health_reason}"
                self._publish_state("rejected", detail=detail)
                return False, detail
        if self.config.use_current_pose_as_home:
            if self._latest_pose is None or self._latest_pose_wall_s is None:
                self._publish_state("rejected", detail="no gated odometry pose available")
                return False, "no gated odometry pose available"
            pose_age_s = monotonic() - self._latest_pose_wall_s
            if pose_age_s > self.config.current_pose_timeout_s:
                detail = f"gated odometry pose is stale: {pose_age_s:.3f}s"
                self._publish_state("rejected", detail=detail)
                return False, detail
        if bool(self.get_parameter("require_navigation_supervisor_ready").value):
            if self._last_supervisor_state_s is None:
                self._publish_state("rejected", detail="navigation supervisor has not published")
                return False, "navigation supervisor has not published"
            supervisor_age_s = monotonic() - self._last_supervisor_state_s
            if supervisor_age_s > float(self.get_parameter("navigation_supervisor_timeout_s").value):
                detail = f"navigation supervisor state is stale: {supervisor_age_s:.3f}s"
                self._publish_state("rejected", detail=detail)
                return False, detail
            if not self._supervisor_ready:
                detail = f"navigation supervisor is not ready: {self._last_supervisor_reason}"
                self._publish_state("rejected", detail=detail)
                return False, detail
        if not self._client.wait_for_server(timeout_sec=self.config.server_timeout_s):
            self._publish_state("rejected", detail=f"action server unavailable: {self.config.action_server}")
            return False, f"action server unavailable: {self.config.action_server}"

        self._active = True
        self._waypoints = self._build_waypoints()
        if not self._waypoints:
            self._active = False
            return False, "no costmap-clear forward goal found"
        self._leg_index = 0
        self._publish_state("starting", detail=source, waypoint_count=len(self._waypoints), waypoints=[asdict(w) for w in self._waypoints])
        self._send_current_leg()
        return True, "mission goal sent"

    def _build_waypoints(self) -> tuple[Pose2DGoal, ...]:
        if not self.config.use_current_pose_as_home:
            return mission_waypoints(self.config)
        if self._latest_pose is None:
            raise RuntimeError("cannot build current-pose round trip without odometry")
        configured_distance = self.config.goal.x_m - self.config.home.x_m
        if self.config.require_costmap_goal_clear:
            selected_goal = self._select_costmap_clear_forward_goal(self._latest_pose, configured_distance)
            if selected_goal is None:
                self._publish_state("rejected", detail="no costmap-clear forward goal found")
                return ()
            self._publish_state(
                "goal_selected",
                requested_distance_m=configured_distance,
                selected_goal=asdict(selected_goal),
            )
            return selected_goal, self._latest_pose
        return relative_round_trip_waypoints(self._latest_pose, configured_distance)

    def _select_costmap_clear_forward_goal(self, home: Pose2DGoal, configured_distance: float) -> Pose2DGoal | None:
        if self._latest_costmap is None or self._latest_costmap_wall_s is None:
            self._publish_state("rejected", detail="global costmap has not published")
            return None
        costmap_age_s = monotonic() - self._latest_costmap_wall_s
        if costmap_age_s > self.config.costmap_timeout_s:
            self._publish_state("rejected", detail=f"global costmap is stale: {costmap_age_s:.3f}s")
            return None
        costmaps = [self._latest_costmap]
        if bool(self.get_parameter("require_local_costmap_goal_clear").value):
            if self._latest_local_costmap is None or self._latest_local_costmap_wall_s is None:
                self._publish_state("rejected", detail="local costmap has not published")
                return None
            local_costmap_age_s = monotonic() - self._latest_local_costmap_wall_s
            if local_costmap_age_s > self.config.costmap_timeout_s:
                self._publish_state("rejected", detail=f"local costmap is stale: {local_costmap_age_s:.3f}s")
                return None
            costmaps.append(self._latest_local_costmap)
        report = explain_corridor_clearance(
            costmaps=tuple(costmaps),
            home=home,
            desired_distance_m=abs(configured_distance),
            min_distance_m=self.config.min_forward_goal_distance_m,
            search_step_m=self.config.forward_goal_search_step_m,
            corridor_step_m=self.config.corridor_check_step_m,
            footprint=RectangularFootprint(
                half_length_m=self.config.footprint_half_length_m,
                half_width_m=self.config.footprint_half_width_m,
                padding_m=self.config.footprint_padding_m,
            ),
            lethal_cost_threshold=self.config.lethal_cost_threshold,
            allow_unknown=self.config.allow_unknown_costmap_goal,
        )
        self._publish_state(
            "corridor_diagnostic",
            requested_distance_m=abs(configured_distance),
            selected_distance_m=None if report.selected_goal is None else _distance_between(home, report.selected_goal),
            report=asdict(report),
        )
        return report.selected_goal

    def _send_current_leg(self) -> None:
        if self._leg_index >= len(self._waypoints):
            self._active = False
            self._goal_handle = None
            self._publish_state("finished", status=0)
            return
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._pose_stamped(self._waypoints[self._leg_index])
        self._publish_state("sending_goal", leg_index=self._leg_index, waypoint=asdict(self._waypoints[self._leg_index]))
        future = self._client.send_goal_async(goal_msg, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def _pose_stamped(self, pose: Pose2DGoal) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self.config.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = pose.x_m
        msg.pose.position.y = pose.y_m
        qz, qw = yaw_to_quaternion_z_w(pose.yaw_rad)
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def _on_goal_response(self, future) -> None:
        self._goal_handle = future.result()
        if self._goal_handle is None or not self._goal_handle.accepted:
            self._active = False
            self._publish_state("rejected", detail="Nav2 rejected mission goal")
            return
        self._publish_state("accepted", detail="Nav2 accepted mission leg", leg_index=self._leg_index)
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        self._publish_state(
            "feedback",
            distance_remaining=float(feedback.distance_remaining),
            recoveries=int(feedback.number_of_recoveries),
            leg_index=self._leg_index,
        )

    def _on_result(self, future) -> None:
        result = future.result()
        self._goal_handle = None
        if int(result.status) == 4:
            self._publish_state("leg_succeeded", status=int(result.status), leg_index=self._leg_index)
            self._leg_index += 1
            self._send_current_leg()
            return
        self._active = False
        self._publish_state("failed", status=int(result.status), leg_index=self._leg_index)

    def _publish_state(self, state: str, **fields: object) -> None:
        payload = {
            "state": state,
            "active": self._active,
            "config": {
                "enabled": self.config.enabled,
                "frame_id": self.config.frame_id,
                "action_server": self.config.action_server,
                "home": asdict(self.config.home),
                "goal": asdict(self.config.goal),
                "use_current_pose_as_home": self.config.use_current_pose_as_home,
            },
            "leg_index": self._leg_index,
            **fields,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _distance_between(a: Pose2DGoal, b: Pose2DGoal) -> float:
    return ((a.x_m - b.x_m) ** 2 + (a.y_m - b.y_m) ** 2) ** 0.5


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RoundTripMissionNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
