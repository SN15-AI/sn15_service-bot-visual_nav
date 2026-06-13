from __future__ import annotations

import json
from pathlib import Path
from time import monotonic
from typing import Any

from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from sn15_bringup.lidar_reference_explorer_core import (
    ReferenceExplorerConfig,
    ReferenceExplorationPlan,
    ReferenceWaypoint,
    build_reference_exploration_plan,
    load_home_pose,
    load_map_yaml,
    write_plan_json,
)
from sn15_bringup.mission_core import yaw_to_quaternion_z_w


CONFIRM_TOKEN = "SN15_LIDAR_REFERENCE_OAK_EXPLORER"


class LidarReferenceExplorerNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_lidar_reference_explorer")
        self._declare_parameters()
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._auto_send_goals = bool(self.get_parameter("auto_send_goals").value)
        self._auto_start = bool(self.get_parameter("auto_start").value)
        self._goal_handle: Any | None = None
        self._active_goal: ReferenceWaypoint | None = None
        self._next_goal_index = 0
        self._goals_sent = 0
        self._goals_succeeded = 0
        self._goals_failed = 0
        self._last_goal_done_s: float | None = None

        if self._auto_send_goals and str(self.get_parameter("confirm").value) != CONFIRM_TOKEN:
            raise ValueError(f"auto_send_goals requires confirm={CONFIRM_TOKEN}")

        state_qos = QoSProfile(depth=1)
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._path_pub = self.create_publisher(NavPath, "~/goal_path", state_qos)
        self._marker_pub = self.create_publisher(MarkerArray, "~/markers", state_qos)
        self._client = ActionClient(self, NavigateToPose, str(self.get_parameter("action_server").value))

        self._plan = self._load_plan()
        self._publish_static_outputs()
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._tick)
        self._publish_state("ready", detail="lidar-reference OAK exploration plan generated")

    def _declare_parameters(self) -> None:
        self.declare_parameter("reference_map_yaml", "maps/vijayawada_office_keepout_mask.yaml")
        self.declare_parameter("oak_map_yaml", "maps/oak_restaurant_home_map_extended_3.yaml")
        self.declare_parameter("reference_home_path", "maps/vijayawada_office_keepout_mask.home.json")
        self.declare_parameter("oak_home_path", "maps/oak_restaurant_home_map_extended_3.home.json")
        self.declare_parameter("output_path", "data/runs/lidar_reference_explorer/plan.json")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("sample_spacing_m", 0.75)
        self.declare_parameter("reference_clearance_m", 0.35)
        self.declare_parameter("oak_goal_clearance_m", 0.25)
        self.declare_parameter("max_goal_distance_from_known_oak_free_m", 0.85)
        self.declare_parameter("max_goals", 40)
        self.declare_parameter("yaw_offset_rad", "auto")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("publish_period_s", 1.0)
        self.declare_parameter("auto_send_goals", False)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("confirm", "")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("server_timeout_s", 5.0)
        self.declare_parameter("goal_pause_s", 0.75)

    def _load_plan(self) -> ReferenceExplorationPlan:
        reference_map = load_map_yaml(str(self.get_parameter("reference_map_yaml").value))
        oak_map = load_map_yaml(str(self.get_parameter("oak_map_yaml").value))
        reference_home = load_home_pose(str(self.get_parameter("reference_home_path").value))
        oak_home = load_home_pose(str(self.get_parameter("oak_home_path").value))
        yaw_param = self.get_parameter("yaw_offset_rad").value
        yaw_offset = None if str(yaw_param).lower() == "auto" else float(yaw_param)
        config = ReferenceExplorerConfig(
            sample_spacing_m=float(self.get_parameter("sample_spacing_m").value),
            reference_clearance_m=float(self.get_parameter("reference_clearance_m").value),
            oak_goal_clearance_m=float(self.get_parameter("oak_goal_clearance_m").value),
            max_goal_distance_from_known_oak_free_m=float(
                self.get_parameter("max_goal_distance_from_known_oak_free_m").value
            ),
            max_goals=int(self.get_parameter("max_goals").value),
            yaw_offset_rad=yaw_offset,
            scale=float(self.get_parameter("scale").value),
        )
        plan = build_reference_exploration_plan(reference_map, oak_map, reference_home, oak_home, config)
        output = write_plan_json(plan, str(self.get_parameter("output_path").value))
        self.get_logger().info(
            f"wrote lidar-reference OAK exploration plan to {output}; "
            f"selected_goals={len(plan.selected_goals)} covered={plan.covered_samples} "
            f"missing={plan.missing_samples} blocked={plan.blocked_samples}"
        )
        return plan

    def _tick(self) -> None:
        self._publish_static_outputs()
        if not self._auto_send_goals:
            self._publish_state("idle", detail="auto_send_goals is false; publishing RViz plan only")
            return
        if not self._auto_start:
            self._publish_state("idle", detail="auto_start is false")
            return
        if self._goal_handle is not None:
            self._publish_state("navigating", goal=self._active_goal_dict())
            return
        if self._next_goal_index >= len(self._plan.selected_goals):
            self._publish_state("finished", detail="all staged reference goals attempted")
            return
        if self._last_goal_done_s is not None and monotonic() - self._last_goal_done_s < float(
            self.get_parameter("goal_pause_s").value
        ):
            self._publish_state("waiting", detail="goal pause")
            return
        if not self._client.wait_for_server(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
            self._publish_state("waiting", detail="NavigateToPose action server unavailable")
            return
        self._send_next_goal()

    def _send_next_goal(self) -> None:
        waypoint = self._plan.selected_goals[self._next_goal_index]
        self._next_goal_index += 1
        if waypoint.goal_pose is None:
            return
        self._active_goal = waypoint
        self._goals_sent += 1
        msg = NavigateToPose.Goal()
        msg.pose = self._pose_stamped(waypoint)
        self._publish_state("sending_goal", goal=self._active_goal_dict())
        future = self._client.send_goal_async(msg, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        try:
            self._goal_handle = future.result()
        except Exception as exc:
            self._record_failed_goal(f"goal request failed: {exc}")
            return
        if self._goal_handle is None or not self._goal_handle.accepted:
            self._record_failed_goal("NavigateToPose rejected staged reference goal")
            return
        self._publish_state("accepted", goal=self._active_goal_dict())
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        self._publish_state(
            "feedback",
            goal=self._active_goal_dict(),
            distance_remaining=float(feedback.distance_remaining),
            recoveries=int(feedback.number_of_recoveries),
        )

    def _on_result(self, future) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._record_failed_goal(f"goal result failed: {exc}")
            return
        self._goal_handle = None
        self._last_goal_done_s = monotonic()
        if int(result.status) == 4:
            self._goals_succeeded += 1
            self._publish_state("goal_succeeded", goal=self._active_goal_dict(), status=int(result.status))
            self._active_goal = None
            return
        self._record_failed_goal(f"NavigateToPose finished with status {int(result.status)}")

    def _record_failed_goal(self, detail: str) -> None:
        self._goals_failed += 1
        self._goal_handle = None
        self._last_goal_done_s = monotonic()
        self._publish_state("goal_failed", detail=detail, goal=self._active_goal_dict())
        self._active_goal = None

    def _publish_static_outputs(self) -> None:
        now = self.get_clock().now().to_msg()
        path = NavPath()
        path.header.frame_id = self._frame_id
        path.header.stamp = now
        path.poses = [self._pose_stamped(waypoint) for waypoint in self._plan.selected_goals if waypoint.goal_pose is not None]
        self._path_pub.publish(path)
        self._marker_pub.publish(self._markers(now))

    def _markers(self, stamp) -> MarkerArray:
        markers: list[Marker] = []
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.append(clear)
        for index, waypoint in enumerate(self._plan.selected_goals):
            if waypoint.goal_pose is None:
                continue
            pose_marker = Marker()
            pose_marker.header.frame_id = self._frame_id
            pose_marker.header.stamp = stamp
            pose_marker.ns = "sn15_lidar_reference_goals"
            pose_marker.id = index * 3 + 1
            pose_marker.type = Marker.SPHERE
            pose_marker.action = Marker.ADD
            pose_marker.pose.position.x = waypoint.goal_pose.x_m
            pose_marker.pose.position.y = waypoint.goal_pose.y_m
            pose_marker.pose.position.z = 0.08
            pose_marker.pose.orientation.w = 1.0
            pose_marker.scale.x = 0.16
            pose_marker.scale.y = 0.16
            pose_marker.scale.z = 0.16
            pose_marker.color.r = 0.05
            pose_marker.color.g = 0.85
            pose_marker.color.b = 0.20
            pose_marker.color.a = 0.95
            markers.append(pose_marker)

            arrow = Marker()
            arrow.header.frame_id = self._frame_id
            arrow.header.stamp = stamp
            arrow.ns = "sn15_lidar_reference_goal_heading"
            arrow.id = index * 3 + 2
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.scale.x = 0.04
            arrow.scale.y = 0.09
            arrow.scale.z = 0.09
            arrow.color.r = 1.0
            arrow.color.g = 0.85
            arrow.color.b = 0.05
            arrow.color.a = 0.95
            arrow.points = [
                Point(x=waypoint.goal_pose.x_m, y=waypoint.goal_pose.y_m, z=0.15),
                Point(x=waypoint.oak_target_pose.x_m, y=waypoint.oak_target_pose.y_m, z=0.15),
            ]
            markers.append(arrow)

            target = Marker()
            target.header.frame_id = self._frame_id
            target.header.stamp = stamp
            target.ns = "sn15_lidar_reference_missing_targets"
            target.id = index * 3 + 3
            target.type = Marker.CUBE
            target.action = Marker.ADD
            target.pose.position.x = waypoint.oak_target_pose.x_m
            target.pose.position.y = waypoint.oak_target_pose.y_m
            target.pose.position.z = 0.05
            target.pose.orientation.w = 1.0
            target.scale.x = 0.12
            target.scale.y = 0.12
            target.scale.z = 0.10
            target.color.r = 1.0
            target.color.g = 0.38
            target.color.b = 0.02
            target.color.a = 0.80
            markers.append(target)
        return MarkerArray(markers=markers)

    def _pose_stamped(self, waypoint: ReferenceWaypoint) -> PoseStamped:
        assert waypoint.goal_pose is not None
        msg = PoseStamped()
        msg.header.frame_id = self._frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = waypoint.goal_pose.x_m
        msg.pose.position.y = waypoint.goal_pose.y_m
        qz, qw = yaw_to_quaternion_z_w(waypoint.goal_pose.yaw_rad)
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def _active_goal_dict(self) -> dict[str, Any] | None:
        if self._active_goal is None:
            return None
        return {
            "sequence": self._active_goal.sequence,
            "status": self._active_goal.status,
            "goal_pose": None
            if self._active_goal.goal_pose is None
            else {
                "x_m": self._active_goal.goal_pose.x_m,
                "y_m": self._active_goal.goal_pose.y_m,
                "yaw_rad": self._active_goal.goal_pose.yaw_rad,
            },
        }

    def _publish_state(self, state: str, **fields: object) -> None:
        payload = {
            "state": state,
            "auto_send_goals": self._auto_send_goals,
            "auto_start": self._auto_start,
            "goals_sent": self._goals_sent,
            "goals_succeeded": self._goals_succeeded,
            "goals_failed": self._goals_failed,
            "next_goal_index": self._next_goal_index,
            "plan_summary": {
                "selected_goals": len(self._plan.selected_goals),
                "all_waypoints": len(self._plan.all_waypoints),
                "reference_free_samples": self._plan.reference_free_samples,
                "covered_samples": self._plan.covered_samples,
                "missing_samples": self._plan.missing_samples,
                "blocked_samples": self._plan.blocked_samples,
            },
            **fields,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LidarReferenceExplorerNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
