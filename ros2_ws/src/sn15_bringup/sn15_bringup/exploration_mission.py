from __future__ import annotations

from dataclasses import asdict
import json
import math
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

from sn15_bringup.exploration_core import ExplorationConfig, ExplorationGoal, select_exploration_goal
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

        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._start_srv = self.create_service(Trigger, "~/start", self._on_start)
        self._stop_srv = self.create_service(Trigger, "~/stop", self._on_stop)
        self._client = ActionClient(self, NavigateToPose, str(self.get_parameter("action_server").value))
        self._goal_handle: Any | None = None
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
        self._failed_goals: list[Pose2DGoal] = []
        self._goals_sent = 0
        self._goals_succeeded = 0
        self._goals_failed = 0
        self._last_goal: ExplorationGoal | None = None

        costmap_volatile_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        costmap_transient_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/sn15_vslam_gate/odometry", self._on_odometry, 20)
        self.create_subscription(String, "/sn15_vslam_gate/health", self._on_vslam_health, 10)
        self.create_subscription(String, "/sn15_navigation_supervisor/state", self._on_supervisor_state, costmap_transient_qos)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, costmap_volatile_qos)
        self.create_subscription(Nav2Costmap, "/global_costmap/costmap_raw", self._on_nav2_costmap, costmap_transient_qos)
        self.create_timer(float(self.get_parameter("planner_period_s").value), self._tick)
        self._publish_state("ready", detail="exploration mission node started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("enabled", False)
        self.declare_parameter("confirm", "")
        self.declare_parameter("auto_start", False)
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("planner_period_s", 1.0)
        self.declare_parameter("server_timeout_s", 10.0)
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
        self.declare_parameter("frontier_min_cluster_cells", 3)
        self.declare_parameter("free_cost_threshold", 40)
        self.declare_parameter("max_traversable_cost", 180)
        self.declare_parameter("lethal_cost_threshold", 253)
        self.declare_parameter("failed_goal_radius_m", 0.35)
        self.declare_parameter("footprint_half_length_m", 0.30)
        self.declare_parameter("footprint_half_width_m", 0.225)
        self.declare_parameter("footprint_padding_m", 0.04)

    def _exploration_config(self) -> ExplorationConfig:
        config = ExplorationConfig(
            min_goal_distance_m=float(self.get_parameter("min_goal_distance_m").value),
            max_goal_distance_m=float(self.get_parameter("max_goal_distance_m").value),
            frontier_min_cluster_cells=int(self.get_parameter("frontier_min_cluster_cells").value),
            free_cost_threshold=int(self.get_parameter("free_cost_threshold").value),
            max_traversable_cost=int(self.get_parameter("max_traversable_cost").value),
            lethal_cost_threshold=int(self.get_parameter("lethal_cost_threshold").value),
            failed_goal_radius_m=float(self.get_parameter("failed_goal_radius_m").value),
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
        response.success = True
        response.message = "exploration mission active"
        self._publish_state("started")
        return response

    def _on_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        self._active = False
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        response.success = True
        response.message = "exploration mission stopping"
        self._publish_state("stopping")
        return response

    def _tick(self) -> None:
        if not self.enabled or not self._active:
            return
        if self._goal_handle is not None:
            return
        if self._goals_sent >= int(self.get_parameter("max_goals").value):
            self._active = False
            self._publish_state("finished", detail="max goals reached")
            return
        ready, reason = self._preflight()
        if not ready:
            self._publish_state("waiting", detail=reason)
            return
        assert self._latest_costmap is not None
        assert self._latest_pose is not None
        plan = select_exploration_goal(
            self._latest_costmap,
            self._latest_pose,
            self._exploration_config(),
            tuple(self._failed_goals),
        )
        if plan.goal is None:
            self._active = False
            self._publish_state("finished", detail=plan.reason, plan=asdict(plan))
            return
        if not self._client.wait_for_server(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
            self._publish_state("waiting", detail="NavigateToPose action server unavailable")
            return
        self._send_goal(plan.goal, plan.reason)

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

    def _send_goal(self, goal: ExplorationGoal, reason: str) -> None:
        self._last_goal = goal
        self._goals_sent += 1
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._pose_stamped(goal.pose)
        self._publish_state("sending_goal", selection_reason=reason, goal=asdict(goal))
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
            self._failed_goals.append(self._last_goal.pose)
            max_failed = 50
            if len(self._failed_goals) > max_failed:
                self._failed_goals = self._failed_goals[-max_failed:]
        self._goal_handle = None
        self._publish_state("goal_failed", detail=detail, failed_goal_count=len(self._failed_goals))

    def _publish_state(self, state: str, **fields: object) -> None:
        payload = {
            "state": state,
            "active": self._active,
            "enabled": self.enabled,
            "goals_sent": self._goals_sent,
            "goals_succeeded": self._goals_succeeded,
            "goals_failed": self._goals_failed,
            "failed_goal_count": len(self._failed_goals),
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
