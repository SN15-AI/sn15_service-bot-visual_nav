from __future__ import annotations

from dataclasses import asdict
import json
import math
import traceback
from time import monotonic
from typing import Any

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap as Nav2Costmap
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import Trigger

from sn15_bringup.exploration_core import ExplorationConfig, ExplorationGoal, select_exploration_goals
from sn15_bringup.mission_core import Costmap2D, Pose2DGoal, RectangularFootprint, yaw_to_quaternion_z_w


CONFIRM_TOKEN = "SN15_NAV2_EXPLORATION"


class ExplorationMissionNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_exploration_mission")
        self._declare_parameters()
        self.enabled = bool(self.get_parameter("enabled").value)
        self.confirm = str(self.get_parameter("confirm").value)
        if self.enabled and self.confirm != CONFIRM_TOKEN:
            raise ValueError(f"enabled exploration mission requires confirm={CONFIRM_TOKEN}")

        state_qos = QoSProfile(depth=1)
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._safety_reset_pub = self.create_publisher(Bool, "/sn15_safety_gate/reset_cmd", 10)
        self._start_srv = self.create_service(Trigger, "~/start", self._on_start)
        self._stop_srv = self.create_service(Trigger, "~/stop", self._on_stop)
        self._client = ActionClient(self, NavigateToPose, str(self.get_parameter("action_server").value))
        self._planner_client = ActionClient(self, ComputePathToPose, str(self.get_parameter("planner_action_server").value))
        self._goal_handle: Any | None = None
        self._planner_goal_handle: Any | None = None
        self._planner_request_in_flight = False
        self._planner_validation_started_s: float | None = None
        self._planner_candidate: ExplorationGoal | None = None
        self._planner_candidate_reason = ""
        self._planner_candidate_successes = 0
        self._planner_candidate_last_path_poses: int | None = None
        self._planner_revalidate_not_before_s: float | None = None
        self._candidate_queue: list[ExplorationGoal] = []
        self._candidate_plan_reason = ""
        self._candidate_batch_total = 0
        self._candidate_batch_tried = 0
        self._unreachable_retry_not_before_s: float | None = None
        self._active = bool(self.get_parameter("auto_start").value)
        self._latest_pose: Pose2DGoal | None = None
        self._latest_pose_s: float | None = None
        self._latest_costmap: Costmap2D | None = None
        self._latest_costmap_s: float | None = None
        self._vslam_ready = False
        self._vslam_reason = "VSLAM health has not published"
        self._vslam_s: float | None = None
        self._supervisor_ready = False
        self._supervisor_reason = "navigation supervisor has not published"
        self._supervisor_s: float | None = None
        self._safety_estopped = True
        self._safety_reason = "safety gate has not published"
        self._safety_s: float | None = None
        self._last_startup_reset_s: float | None = None
        self._recent_failed_goals: list[Pose2DGoal] = []
        self._goals_sent = 0
        self._goals_succeeded = 0
        self._goals_failed = 0
        self._planner_candidates_rejected = 0
        self._last_goal: ExplorationGoal | None = None

        costmap_volatile_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        costmap_transient_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/sn15_vslam_gate/odometry", self._on_odometry, 20)
        self.create_subscription(String, "/sn15_vslam_gate/health", self._on_vslam_health, 10)
        self.create_subscription(String, "/sn15_navigation_supervisor/state", self._on_supervisor_state, costmap_transient_qos)
        self.create_subscription(String, "/sn15_safety_gate/state", self._on_safety_state, costmap_transient_qos)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, costmap_volatile_qos)
        self.create_subscription(Nav2Costmap, "/global_costmap/costmap_raw", self._on_nav2_costmap, costmap_transient_qos)
        self._timer = self.create_timer(float(self.get_parameter("planner_period_s").value), self._tick)
        self._publish_state("ready", detail="exploration mission node started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("enabled", False)
        self.declare_parameter("confirm", "")
        self.declare_parameter("auto_start", False)
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("planner_period_s", 1.0)
        self.declare_parameter("server_timeout_s", 10.0)
        self.declare_parameter("planner_action_server", "compute_path_to_pose")
        self.declare_parameter("planner_id", "GridBased")
        self.declare_parameter("require_reachable_plan", True)
        self.declare_parameter("planner_validation_timeout_s", 4.0)
        self.declare_parameter("planner_validation_successes_required", 2)
        self.declare_parameter("planner_revalidation_delay_s", 0.35)
        self.declare_parameter("unreachable_candidate_retry_pause_s", 5.0)
        self.declare_parameter("min_valid_plan_poses", 2)
        self.declare_parameter("goal_pause_s", 0.5)
        self.declare_parameter("max_goals", 30)
        self.declare_parameter("require_vslam_ready", True)
        self.declare_parameter("vslam_timeout_s", 2.0)
        self.declare_parameter("require_navigation_supervisor_ready", True)
        self.declare_parameter("navigation_supervisor_timeout_s", 2.0)
        self.declare_parameter("pose_timeout_s", 1.0)
        self.declare_parameter("costmap_timeout_s", 2.0)
        self.declare_parameter("min_goal_distance_m", 0.45)
        self.declare_parameter("max_goal_distance_m", 3.0)
        self.declare_parameter("escape_min_goal_distance_m", 0.12)
        self.declare_parameter("frontier_min_cluster_cells", 3)
        self.declare_parameter("free_cost_threshold", 40)
        self.declare_parameter("max_traversable_cost", 180)
        self.declare_parameter("lethal_cost_threshold", 253)
        self.declare_parameter("forward_alignment_weight", 18.0)
        self.declare_parameter("reverse_alignment_penalty", 18.0)
        self.declare_parameter("heading_error_weight", 4.0)
        self.declare_parameter("max_candidate_goals", 24)
        self.declare_parameter("footprint_half_length_m", 0.275)
        self.declare_parameter("footprint_half_width_m", 0.210)
        self.declare_parameter("footprint_padding_m", 0.04)

    def _exploration_config(self) -> ExplorationConfig:
        config = ExplorationConfig(
            min_goal_distance_m=float(self.get_parameter("min_goal_distance_m").value),
            max_goal_distance_m=float(self.get_parameter("max_goal_distance_m").value),
            escape_min_goal_distance_m=float(self.get_parameter("escape_min_goal_distance_m").value),
            frontier_min_cluster_cells=int(self.get_parameter("frontier_min_cluster_cells").value),
            free_cost_threshold=int(self.get_parameter("free_cost_threshold").value),
            max_traversable_cost=int(self.get_parameter("max_traversable_cost").value),
            lethal_cost_threshold=int(self.get_parameter("lethal_cost_threshold").value),
            forward_alignment_weight=float(self.get_parameter("forward_alignment_weight").value),
            reverse_alignment_penalty=float(self.get_parameter("reverse_alignment_penalty").value),
            heading_error_weight=float(self.get_parameter("heading_error_weight").value),
            max_candidate_goals=int(self.get_parameter("max_candidate_goals").value),
            footprint=RectangularFootprint(
                half_length_m=float(self.get_parameter("footprint_half_length_m").value),
                half_width_m=float(self.get_parameter("footprint_half_width_m").value),
                padding_m=float(self.get_parameter("footprint_padding_m").value),
            ),
        )
        config.validate()
        return config

    def _on_odometry(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        yaw = _yaw_from_quaternion(
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )
        self._latest_pose = Pose2DGoal(float(pose.position.x), float(pose.position.y), yaw)
        self._latest_pose_s = monotonic()

    def _on_vslam_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._vslam_ready = False
            self._vslam_reason = "invalid VSLAM health JSON"
            self._vslam_s = monotonic()
            return
        self._vslam_ready = bool(payload.get("ready", False))
        self._vslam_reason = str(payload.get("reason", ""))
        self._vslam_s = monotonic()

    def _on_supervisor_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._supervisor_ready = False
            self._supervisor_reason = "invalid navigation supervisor JSON"
            self._supervisor_s = monotonic()
            return
        self._supervisor_ready = bool(payload.get("ready", False))
        self._supervisor_reason = str(payload.get("reason", ""))
        self._supervisor_s = monotonic()

    def _on_safety_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._safety_estopped = True
            self._safety_reason = "invalid safety gate JSON"
            self._safety_s = monotonic()
            return
        self._safety_estopped = bool(payload.get("estopped", True))
        self._safety_reason = str(payload.get("reason", payload.get("detail", "")))
        self._safety_s = monotonic()

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        self._latest_costmap = Costmap2D(
            width=int(msg.info.width),
            height=int(msg.info.height),
            resolution_m=float(msg.info.resolution),
            origin_x_m=float(msg.info.origin.position.x),
            origin_y_m=float(msg.info.origin.position.y),
            data=tuple(int(value) for value in msg.data),
        )
        self._latest_costmap_s = monotonic()

    def _on_nav2_costmap(self, msg: Nav2Costmap) -> None:
        self._latest_costmap = Costmap2D(
            width=int(msg.metadata.size_x),
            height=int(msg.metadata.size_y),
            resolution_m=float(msg.metadata.resolution),
            origin_x_m=float(msg.metadata.origin.position.x),
            origin_y_m=float(msg.metadata.origin.position.y),
            data=tuple(int(value) for value in msg.data),
        )
        self._latest_costmap_s = monotonic()

    def _on_start(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._active = True
        self._maybe_clear_startup_latch(force=True)
        response.success = True
        response.message = "exploration mission active"
        self._publish_state("started")
        return response

    def _on_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._active = False
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        if self._planner_goal_handle is not None:
            self._planner_goal_handle.cancel_goal_async()
        self._clear_planner_validation()
        self._candidate_queue.clear()
        response.success = True
        response.message = "exploration mission stopping"
        self._publish_state("stopping")
        return response

    def _tick(self) -> None:
        try:
            self._tick_impl()
        except Exception as exc:
            self.get_logger().error(f"exploration tick failed: {exc}\n{traceback.format_exc()}")
            self._publish_state("error", detail=str(exc))

    def _tick_impl(self) -> None:
        if not self.enabled or not self._active:
            self._publish_state("idle", detail="mission disabled or inactive")
            return
        self._maybe_clear_startup_latch()
        if self._goal_handle is not None:
            self._publish_state(
                "navigating",
                goal=asdict(self._last_goal) if self._last_goal else None,
                safety_estopped=self._safety_estopped,
                safety_reason=self._safety_reason,
            )
            return
        if self._planner_request_in_flight or self._planner_goal_handle is not None or self._planner_candidate is not None:
            if self._planner_validation_timed_out():
                self._reject_planner_candidate("planner validation timed out")
                self._validate_next_candidate()
            elif self._planner_candidate is not None and self._ready_for_revalidation():
                self._send_planner_request_for_current_candidate()
            else:
                self._publish_state(
                    "validating_goal",
                    goal=asdict(self._planner_candidate) if self._planner_candidate else None,
                    candidates_total=self._candidate_batch_total,
                    candidates_tried=self._candidate_batch_tried,
                    planner_validation_successes=self._planner_candidate_successes,
                    planner_validation_successes_required=int(self.get_parameter("planner_validation_successes_required").value),
                )
            return
        if self._candidate_queue:
            self._validate_next_candidate()
            return
        if self._goals_sent >= int(self.get_parameter("max_goals").value):
            self._active = False
            self._publish_state("finished", detail="max goals reached")
            return
        ready, reason = self._preflight()
        if not ready:
            self._publish_state("waiting", detail=reason)
            return
        if self._unreachable_retry_not_before_s is not None and monotonic() < self._unreachable_retry_not_before_s:
            self._publish_state(
                "waiting",
                detail="recent candidate batch was unreachable; waiting for map/costmap update before retry",
                retry_after_s=round(self._unreachable_retry_not_before_s - monotonic(), 3),
            )
            return
        assert self._latest_costmap is not None
        assert self._latest_pose is not None
        plan = select_exploration_goals(
            self._latest_costmap,
            self._latest_pose,
            self._exploration_config(),
        )
        if plan.goal is None:
            self._active = False
            self._publish_state("finished", detail=plan.reason, plan=asdict(plan))
            return
        if not self._client.wait_for_server(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
            self._publish_state("waiting", detail="NavigateToPose action server unavailable")
            return
        candidates = list(plan.candidate_goals or ((plan.goal,) if plan.goal is not None else ()))
        self._candidate_queue = candidates
        self._candidate_plan_reason = plan.reason
        self._candidate_batch_total = len(candidates)
        self._candidate_batch_tried = 0
        self._unreachable_retry_not_before_s = None
        if bool(self.get_parameter("require_reachable_plan").value):
            if not self._planner_client.wait_for_server(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
                self._publish_state("waiting", detail="ComputePathToPose action server unavailable", plan=asdict(plan))
                return
            self._validate_next_candidate()
            return
        self._send_goal(candidates[0], plan.reason, planned_path_poses=None)

    def _maybe_clear_startup_latch(self, *, force: bool = False) -> None:
        if not self._safety_estopped:
            return
        if self._safety_reason != "startup latch":
            return
        now_s = monotonic()
        if not force and self._last_startup_reset_s is not None and now_s - self._last_startup_reset_s < 0.5:
            return
        self._last_startup_reset_s = now_s
        self._safety_reset_pub.publish(Bool(data=True))
        self._publish_state("clearing_startup_latch", safety_reason=self._safety_reason)

    def _preflight(self) -> tuple[bool, str]:
        now_s = monotonic()
        if self._latest_pose is None or self._latest_pose_s is None:
            return False, "gated VSLAM odometry has not published"
        if now_s - self._latest_pose_s > float(self.get_parameter("pose_timeout_s").value):
            return False, "gated VSLAM odometry is stale"
        if self._latest_costmap is None or self._latest_costmap_s is None:
            return False, "global costmap has not published"
        if now_s - self._latest_costmap_s > float(self.get_parameter("costmap_timeout_s").value):
            return False, "global costmap is stale"
        if bool(self.get_parameter("require_vslam_ready").value):
            if self._vslam_s is None:
                return False, "VSLAM health has not published"
            if now_s - self._vslam_s > float(self.get_parameter("vslam_timeout_s").value):
                return False, "VSLAM health is stale"
            if not self._vslam_ready:
                return False, f"VSLAM not ready: {self._vslam_reason}"
        if bool(self.get_parameter("require_navigation_supervisor_ready").value):
            if self._supervisor_s is None:
                return False, "navigation supervisor has not published"
            if now_s - self._supervisor_s > float(self.get_parameter("navigation_supervisor_timeout_s").value):
                return False, "navigation supervisor state is stale"
            if not self._supervisor_ready:
                return False, f"navigation supervisor not ready: {self._supervisor_reason}"
        return True, "ready"

    def _validate_next_candidate(self) -> None:
        if not self._candidate_queue:
            self._unreachable_retry_not_before_s = monotonic() + float(self.get_parameter("unreachable_candidate_retry_pause_s").value)
            self._publish_state(
                "waiting",
                detail="no candidate produced a reachable Nav2 path",
                candidates_total=self._candidate_batch_total,
                candidates_tried=self._candidate_batch_tried,
                planner_candidates_rejected=self._planner_candidates_rejected,
            )
            return
        goal = self._candidate_queue.pop(0)
        self._planner_candidate = goal
        self._planner_candidate_reason = self._candidate_plan_reason
        self._planner_candidate_successes = 0
        self._planner_candidate_last_path_poses = None
        self._planner_revalidate_not_before_s = None
        self._candidate_batch_tried += 1
        self._send_planner_request_for_current_candidate()

    def _send_planner_request_for_current_candidate(self) -> None:
        goal = self._planner_candidate
        if goal is None:
            return
        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = self._pose_stamped(goal.pose)
        goal_msg.planner_id = str(self.get_parameter("planner_id").value)
        goal_msg.use_start = False
        self._planner_validation_started_s = monotonic()
        self._planner_request_in_flight = True
        self._planner_revalidate_not_before_s = None
        self._publish_state(
            "validating_goal",
            goal=asdict(goal),
            candidates_total=self._candidate_batch_total,
            candidates_tried=self._candidate_batch_tried,
            planner_validation_successes=self._planner_candidate_successes,
            planner_validation_successes_required=int(self.get_parameter("planner_validation_successes_required").value),
        )
        future = self._planner_client.send_goal_async(goal_msg)
        future.add_done_callback(self._on_planner_goal_response)

    def _on_planner_goal_response(self, future) -> None:
        self._planner_request_in_flight = False
        try:
            self._planner_goal_handle = future.result()
        except Exception as exc:
            self._reject_planner_candidate(f"planner rejected request: {exc}")
            self._validate_next_candidate()
            return
        if self._planner_goal_handle is None or not self._planner_goal_handle.accepted:
            self._reject_planner_candidate("planner rejected exploration candidate")
            self._validate_next_candidate()
            return
        result_future = self._planner_goal_handle.get_result_async()
        result_future.add_done_callback(self._on_planner_result)

    def _on_planner_result(self, future) -> None:
        candidate = self._planner_candidate
        reason = self._planner_candidate_reason
        self._planner_goal_handle = None
        try:
            result = future.result()
        except Exception as exc:
            self._reject_planner_candidate(f"planner result failed: {exc}")
            self._validate_next_candidate()
            return
        status = int(result.status)
        path = getattr(result.result, "path", None)
        path_poses = 0 if path is None else len(path.poses)
        if status == 4 and candidate is not None and path_poses >= int(self.get_parameter("min_valid_plan_poses").value):
            self._planner_candidate_successes += 1
            self._planner_candidate_last_path_poses = path_poses
            required_successes = int(self.get_parameter("planner_validation_successes_required").value)
            if self._planner_candidate_successes >= required_successes:
                self._clear_planner_validation()
                self._candidate_queue.clear()
                self._send_goal(candidate, reason, planned_path_poses=path_poses)
                return
            self._planner_validation_started_s = None
            self._planner_revalidate_not_before_s = monotonic() + float(self.get_parameter("planner_revalidation_delay_s").value)
            self._publish_state(
                "candidate_plan_seen",
                goal=asdict(candidate),
                planned_path_poses=path_poses,
                planner_validation_successes=self._planner_candidate_successes,
                planner_validation_successes_required=required_successes,
            )
            return
        self._reject_planner_candidate(f"planner could not reach candidate: status={status} path_poses={path_poses}")
        self._validate_next_candidate()

    def _planner_validation_timed_out(self) -> bool:
        if self._planner_validation_started_s is None:
            return False
        return monotonic() - self._planner_validation_started_s > float(self.get_parameter("planner_validation_timeout_s").value)

    def _ready_for_revalidation(self) -> bool:
        return self._planner_revalidate_not_before_s is not None and monotonic() >= self._planner_revalidate_not_before_s

    def _reject_planner_candidate(self, detail: str) -> None:
        candidate = self._planner_candidate
        if self._planner_goal_handle is not None:
            self._planner_goal_handle.cancel_goal_async()
        self._planner_candidates_rejected += 1
        self._clear_planner_validation()
        self._publish_state(
            "candidate_rejected",
            detail=detail,
            goal=asdict(candidate) if candidate else None,
            candidates_total=self._candidate_batch_total,
            candidates_tried=self._candidate_batch_tried,
            planner_candidates_rejected=self._planner_candidates_rejected,
        )

    def _clear_planner_validation(self) -> None:
        self._planner_goal_handle = None
        self._planner_request_in_flight = False
        self._planner_validation_started_s = None
        self._planner_candidate = None
        self._planner_candidate_reason = ""
        self._planner_candidate_successes = 0
        self._planner_candidate_last_path_poses = None
        self._planner_revalidate_not_before_s = None

    def _send_goal(self, goal: ExplorationGoal, reason: str, *, planned_path_poses: int | None) -> None:
        self._last_goal = goal
        self._goals_sent += 1
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._pose_stamped(goal.pose)
        self._publish_state("sending_goal", selection_reason=reason, goal=asdict(goal), planned_path_poses=planned_path_poses)
        future = self._client.send_goal_async(goal_msg, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def _pose_stamped(self, pose: Pose2DGoal) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = str(self.get_parameter("frame_id").value)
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
            self._record_failed_goal("Nav2 rejected exploration goal")
            return
        self._publish_state("accepted", goal=asdict(self._last_goal) if self._last_goal else None)
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        self._publish_state(
            "feedback",
            distance_remaining=float(feedback.distance_remaining),
            recoveries=int(feedback.number_of_recoveries),
        )

    def _on_result(self, future) -> None:
        result = future.result()
        self._goal_handle = None
        if int(result.status) == 4:
            self._goals_succeeded += 1
            self._publish_state("goal_succeeded", status=int(result.status))
            return
        self._record_failed_goal(f"Nav2 goal failed with status {int(result.status)}")

    def _record_failed_goal(self, detail: str) -> None:
        self._goals_failed += 1
        if self._last_goal is not None:
            self._recent_failed_goals.append(self._last_goal.pose)
            max_recent_failures = 50
            if len(self._recent_failed_goals) > max_recent_failures:
                self._recent_failed_goals = self._recent_failed_goals[-max_recent_failures:]
        self._goal_handle = None
        self._publish_state("goal_failed", detail=detail)

    def _publish_state(self, state: str, **fields: object) -> None:
        payload = {
            "state": state,
            "active": self._active,
            "enabled": self.enabled,
            "goals_sent": self._goals_sent,
            "goals_succeeded": self._goals_succeeded,
            "goals_failed": self._goals_failed,
            "recent_failed_goal_count": len(self._recent_failed_goals),
            "planner_candidates_rejected": self._planner_candidates_rejected,
            "safety_estopped": self._safety_estopped,
            "safety_reason": self._safety_reason,
            **fields,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ExplorationMissionNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
