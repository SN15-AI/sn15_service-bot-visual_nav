from __future__ import annotations

import json
from datetime import datetime
from math import atan2
from pathlib import Path
from time import monotonic
from typing import Any

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_msgs.msg import String

from sn15_bringup.lidar_reference_explorer_core import (
    Pose2D,
    ReferenceExplorerConfig,
    build_reference_exploration_plan,
    load_home_pose,
    load_map_yaml,
    write_plan_json,
)
from sn15_bringup.mission_core import yaw_to_quaternion_z_w


CONFIRM_TOKEN = "SN15_OAK_REFERENCE_GUIDED_MAPPER"


class OakReferenceGuidedMapper(Node):
    """Iterative lidar-reference exploration while OAK SLAM remains the map authority."""

    def __init__(self) -> None:
        super().__init__("sn15_oak_reference_guided_mapper")
        self._declare_parameters()
        self._enabled = bool(self.get_parameter("enabled").value)
        self._auto_start = bool(self.get_parameter("auto_start").value)
        if self._enabled and str(self.get_parameter("confirm").value) != CONFIRM_TOKEN:
            raise ValueError(f"enabled reference-guided mapper requires confirm={CONFIRM_TOKEN}")

        self._odom: Odometry | None = None
        self._odom_s = 0.0
        self._started_s = monotonic()
        self._cycle = 0
        self._goals_sent = 0
        self._goals_succeeded = 0
        self._goals_failed = 0
        self._phase = "starting"
        self._detail = ""
        self._current_map_prefix = ""
        self._current_goal: dict[str, Any] | None = None
        self._goal_handle: Any | None = None
        self._save_future: Any | None = None
        self._serialize_future: Any | None = None
        self._goal_request_pending = False
        self._last_goal_done_s = 0.0
        self._last_cycle_started_s = 0.0
        self._oak_home_written = False

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "~/state", qos)
        self.create_subscription(Odometry, str(self.get_parameter("odometry_topic").value), self._on_odom, 20)
        self._save_client = self.create_client(SaveMap, str(self.get_parameter("save_map_service").value))
        self._serialize_client = self.create_client(
            SerializePoseGraph,
            str(self.get_parameter("serialize_map_service").value),
        )
        self._nav_client = ActionClient(self, NavigateToPose, str(self.get_parameter("action_server").value))
        self.create_timer(float(self.get_parameter("period_s").value), self._tick)
        self._publish_state("starting", detail="OAK reference-guided mapper created")

    def _declare_parameters(self) -> None:
        self.declare_parameter("enabled", False)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("confirm", "")
        self.declare_parameter("reference_map_yaml", "maps/vijayawada_office_keepout_mask.yaml")
        self.declare_parameter("reference_home_path", "maps/vijayawada_office_keepout_mask.home.json")
        self.declare_parameter("oak_home_path", "maps/oak_fresh_reference.home.json")
        self.declare_parameter("map_save_prefix", "maps/oak_fresh_reference")
        self.declare_parameter("plan_output_dir", "data/runs/oak_reference_guided_mapper")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("odometry_topic", "/sn15_vslam_gate/odometry")
        self.declare_parameter("action_server", "navigate_to_pose")
        self.declare_parameter("save_map_service", "/slam_toolbox/save_map")
        self.declare_parameter("serialize_map_service", "/slam_toolbox/serialize_map")
        self.declare_parameter("serialize_posegraph", True)
        self.declare_parameter("write_oak_home_from_first_odom", True)
        self.declare_parameter("overwrite_oak_home", True)
        self.declare_parameter("max_odom_age_s", 0.75)
        self.declare_parameter("initial_wait_s", 3.0)
        self.declare_parameter("cycle_pause_s", 2.0)
        self.declare_parameter("server_timeout_s", 1.0)
        self.declare_parameter("max_cycles", 12)
        self.declare_parameter("max_goal_failures", 4)
        self.declare_parameter("sample_spacing_m", 0.75)
        self.declare_parameter("reference_clearance_m", 0.35)
        self.declare_parameter("oak_goal_clearance_m", 0.25)
        self.declare_parameter("max_goal_distance_from_known_oak_free_m", 0.85)
        self.declare_parameter("max_goals_per_cycle", 1)
        self.declare_parameter("yaw_offset_rad", "auto")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("period_s", 0.25)

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg
        self._odom_s = monotonic()

    def _tick(self) -> None:
        if not self._enabled:
            self._publish_state("disabled", detail="enabled is false")
            return
        if not self._auto_start:
            self._publish_state("idle", detail="auto_start is false")
            return
        if self._phase == "fault":
            self._publish_state("fault", detail=self._detail)
            return
        if self._goals_failed >= int(self.get_parameter("max_goal_failures").value):
            self._publish_state("fault", detail="max_goal_failures reached")
            return
        if self._cycle >= int(self.get_parameter("max_cycles").value):
            self._publish_state("finished", detail="max_cycles reached")
            return
        if not self._ensure_oak_home():
            return
        if (
            self._save_future is not None
            or self._serialize_future is not None
            or self._goal_request_pending
            or self._goal_handle is not None
        ):
            self._publish_state(self._phase, detail=self._detail, goal=self._current_goal)
            return
        if self._last_goal_done_s and monotonic() - self._last_goal_done_s < float(self.get_parameter("cycle_pause_s").value):
            self._publish_state("waiting", detail="cycle pause after goal")
            return
        self._start_cycle()

    def _ensure_oak_home(self) -> bool:
        path = Path(str(self.get_parameter("oak_home_path").value)).expanduser()
        if self._oak_home_written:
            return True
        if path.exists() and not bool(self.get_parameter("overwrite_oak_home").value):
            self._oak_home_written = True
            return True
        if not bool(self.get_parameter("write_oak_home_from_first_odom").value):
            self._oak_home_written = True
            return True
        now_s = monotonic()
        if now_s - self._started_s < float(self.get_parameter("initial_wait_s").value):
            self._publish_state("waiting_for_initial_settle", detail="waiting before writing fresh OAK home")
            return False
        if self._odom is None or now_s - self._odom_s > float(self.get_parameter("max_odom_age_s").value):
            self._publish_state("waiting_for_odom", detail="need fresh OAK VSLAM odometry to write OAK home")
            return False
        path.parent.mkdir(parents=True, exist_ok=True)
        home = self._pose_from_odom(self._odom)
        payload = {
            "format": "sn15_static_map_home_pose_v1",
            "frame_id": str(self.get_parameter("frame_id").value),
            "label": "home",
            "map_yaml": str(self.get_parameter("map_save_prefix").value) + ".yaml",
            "pose": {
                "x_m": home.x_m,
                "y_m": home.y_m,
                "yaw_rad": home.yaw_rad,
                "yaw_deg": home.yaw_rad * 180.0 / 3.141592653589793,
            },
            "source": "sn15_oak_reference_guided_mapper_first_oak_odom",
            "updated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        }
        path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        self._oak_home_written = True
        self.get_logger().info(f"wrote fresh OAK home pose to {path}: {payload['pose']}")
        return True

    def _start_cycle(self) -> None:
        self._cycle += 1
        self._last_cycle_started_s = monotonic()
        base_prefix = Path(str(self.get_parameter("map_save_prefix").value)).expanduser()
        self._current_map_prefix = str(base_prefix.parent / f"{base_prefix.name}_cycle{self._cycle:02d}")
        if not self._save_client.wait_for_service(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
            self._cycle -= 1
            self._publish_state("waiting_for_slam_toolbox", detail="save_map service unavailable")
            return
        request = SaveMap.Request()
        request.name.data = self._current_map_prefix
        self._phase = "saving_map"
        self._detail = f"saving live OAK SLAM map to {self._current_map_prefix}"
        self._save_future = self._save_client.call_async(request)
        self._save_future.add_done_callback(self._on_save_done)
        self._publish_state(self._phase, detail=self._detail)

    def _on_save_done(self, future: Any) -> None:
        self._save_future = None
        try:
            future.result()
        except Exception as exc:
            self._cycle -= 1
            self._phase = "waiting"
            self._detail = f"save_map failed: {exc}"
            return
        if bool(self.get_parameter("serialize_posegraph").value):
            if not self._serialize_client.wait_for_service(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
                self._phase = "planning"
                self._detail = "serialize_map unavailable; planning from saved occupancy map only"
                self._plan_and_send()
                return
            request = SerializePoseGraph.Request()
            request.filename = self._current_map_prefix
            self._phase = "serializing_posegraph"
            self._detail = f"serializing OAK posegraph to {self._current_map_prefix}"
            self._serialize_future = self._serialize_client.call_async(request)
            self._serialize_future.add_done_callback(self._on_serialize_done)
            return
        self._plan_and_send()

    def _on_serialize_done(self, future: Any) -> None:
        self._serialize_future = None
        try:
            future.result()
        except Exception as exc:
            self.get_logger().warning(f"serialize_map failed; continuing with saved occupancy map: {exc}")
        self._plan_and_send()

    def _plan_and_send(self) -> None:
        self._phase = "planning"
        oak_yaml = Path(self._current_map_prefix + ".yaml")
        if not oak_yaml.exists():
            self._cycle -= 1
            self._detail = f"saved OAK map yaml not found: {oak_yaml}"
            return
        try:
            yaw_param = str(self.get_parameter("yaw_offset_rad").value)
            yaw_offset = None if yaw_param.lower() == "auto" else float(yaw_param)
            plan = build_reference_exploration_plan(
                load_map_yaml(str(self.get_parameter("reference_map_yaml").value)),
                load_map_yaml(oak_yaml),
                load_home_pose(str(self.get_parameter("reference_home_path").value)),
                load_home_pose(str(self.get_parameter("oak_home_path").value)),
                ReferenceExplorerConfig(
                    sample_spacing_m=float(self.get_parameter("sample_spacing_m").value),
                    reference_clearance_m=float(self.get_parameter("reference_clearance_m").value),
                    oak_goal_clearance_m=float(self.get_parameter("oak_goal_clearance_m").value),
                    max_goal_distance_from_known_oak_free_m=float(
                        self.get_parameter("max_goal_distance_from_known_oak_free_m").value
                    ),
                    max_goals=int(self.get_parameter("max_goals_per_cycle").value),
                    yaw_offset_rad=yaw_offset,
                    scale=float(self.get_parameter("scale").value),
                ),
            )
            output_dir = Path(str(self.get_parameter("plan_output_dir").value)).expanduser()
            plan_path = output_dir / f"cycle{self._cycle:02d}_plan.json"
            write_plan_json(plan, plan_path)
        except Exception as exc:
            self._phase = "fault"
            self._detail = f"reference-guided planning failed: {exc}"
            return
        if not plan.selected_goals:
            self._phase = "finished"
            self._detail = (
                f"no staged OAK goals remain; covered={plan.covered_samples} "
                f"missing={plan.missing_samples} blocked={plan.blocked_samples}"
            )
            self._publish_state(self._phase, detail=self._detail, map_yaml=str(oak_yaml), plan_path=str(plan_path))
            self._cycle = int(self.get_parameter("max_cycles").value)
            return
        waypoint = plan.selected_goals[0]
        if waypoint.goal_pose is None:
            self._phase = "waiting"
            self._detail = "selected waypoint had no goal pose"
            return
        if not self._nav_client.wait_for_server(timeout_sec=float(self.get_parameter("server_timeout_s").value)):
            self._cycle -= 1
            self._phase = "waiting_for_nav2"
            self._detail = "NavigateToPose action server unavailable"
            return
        self._current_goal = {
            "cycle": self._cycle,
            "goal_pose": {
                "x_m": waypoint.goal_pose.x_m,
                "y_m": waypoint.goal_pose.y_m,
                "yaw_rad": waypoint.goal_pose.yaw_rad,
            },
            "oak_target_pose": {
                "x_m": waypoint.oak_target_pose.x_m,
                "y_m": waypoint.oak_target_pose.y_m,
                "yaw_rad": waypoint.oak_target_pose.yaw_rad,
            },
            "plan_path": str(plan_path),
            "map_yaml": str(oak_yaml),
        }
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_stamped(waypoint.goal_pose)
        self._goals_sent += 1
        self._phase = "sending_goal"
        self._detail = "sending staged goal in known OAK free space"
        self._goal_request_pending = True
        send_future = self._nav_client.send_goal_async(goal, feedback_callback=self._on_goal_feedback)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future: Any) -> None:
        self._goal_request_pending = False
        try:
            self._goal_handle = future.result()
        except Exception as exc:
            self._record_goal_failed(f"goal request failed: {exc}")
            return
        if self._goal_handle is None or not self._goal_handle.accepted:
            self._record_goal_failed("NavigateToPose rejected staged OAK goal")
            return
        self._phase = "navigating"
        self._detail = "NavigateToPose accepted staged OAK goal"
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self._on_goal_result)

    def _on_goal_feedback(self, feedback_msg: Any) -> None:
        feedback = feedback_msg.feedback
        self._publish_state(
            "navigating",
            detail="goal feedback",
            goal=self._current_goal,
            distance_remaining=float(feedback.distance_remaining),
            recoveries=int(feedback.number_of_recoveries),
        )

    def _on_goal_result(self, future: Any) -> None:
        try:
            result = future.result()
        except Exception as exc:
            self._record_goal_failed(f"goal result failed: {exc}")
            return
        self._goal_handle = None
        self._last_goal_done_s = monotonic()
        if int(result.status) == 4:
            self._goals_succeeded += 1
            self._phase = "goal_succeeded"
            self._detail = "staged OAK goal reached; saving and replanning next cycle"
            self._publish_state(self._phase, detail=self._detail, goal=self._current_goal)
            self._current_goal = None
            return
        self._record_goal_failed(f"NavigateToPose finished with status {int(result.status)}")

    def _record_goal_failed(self, detail: str) -> None:
        self._goals_failed += 1
        self._goal_handle = None
        self._last_goal_done_s = monotonic()
        self._phase = "goal_failed"
        self._detail = detail
        self._publish_state(self._phase, detail=detail, goal=self._current_goal)
        self._current_goal = None

    def _pose_stamped(self, pose: Pose2D) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = str(self.get_parameter("frame_id").value)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = pose.x_m
        msg.pose.position.y = pose.y_m
        qz, qw = yaw_to_quaternion_z_w(pose.yaw_rad)
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def _pose_from_odom(self, msg: Odometry) -> Pose2D:
        pose = msg.pose.pose
        q = pose.orientation
        yaw = atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return Pose2D(float(pose.position.x), float(pose.position.y), yaw)

    def _publish_state(self, state: str, **fields: object) -> None:
        payload = {
            "state": state,
            "enabled": self._enabled,
            "auto_start": self._auto_start,
            "cycle": self._cycle,
            "goals_sent": self._goals_sent,
            "goals_succeeded": self._goals_succeeded,
            "goals_failed": self._goals_failed,
            "current_map_prefix": self._current_map_prefix,
            **fields,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = OakReferenceGuidedMapper()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
