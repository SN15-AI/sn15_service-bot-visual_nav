from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path
from time import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from sn15_bringup.map_odom_anchor_core import (
    Pose2D,
    Transform2D,
    compose,
    map_to_odom_from_pose_estimate,
    quaternion_z_w_from_yaw,
    yaw_from_quaternion_z_w,
)


def startup_pose_source_order(startup_pose_source: str, *, saved_home_defines_odom_origin: bool) -> list[str]:
    value = startup_pose_source.strip().lower()
    aliases = {
        "home": "saved_home",
        "saved-home": "saved_home",
        "saved_home": "saved_home",
        "last_known": "current_pose",
        "last-known": "current_pose",
        "current": "current_pose",
        "current_pose": "current_pose",
        "anchor": "map_odom_anchor",
        "map_odom": "map_odom_anchor",
        "map_odom_anchor": "map_odom_anchor",
    }
    if value in {"", "auto"}:
        value = "saved_home" if saved_home_defines_odom_origin else "current_pose"
    primary = aliases.get(value, value)
    fallback = ["saved_home", "current_pose", "map_odom_anchor"]
    ordered = [primary]
    ordered.extend(source for source in fallback if source not in ordered)
    return ordered


def persisted_pose_defines_odom_origin(source_kind: str | None, *, saved_home_defines_odom_origin: bool) -> bool:
    return bool(saved_home_defines_odom_origin and source_kind == "saved_home")


class MapOdomAnchor(Node):
    def __init__(self) -> None:
        super().__init__("sn15_map_odom_anchor")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("initialpose_topic", "/initialpose")
        self.declare_parameter("odometry_topic", "/sn15_vslam_gate/odometry")
        self.declare_parameter("vslam_health_topic", "/sn15_vslam_gate/health")
        self.declare_parameter("require_vslam_health", True)
        self.declare_parameter("static_map_topic", "/sn15/static_map")
        self.declare_parameter("state_topic", "~/state")
        self.declare_parameter("traversed_path_topic", "/sn15/traversed_path")
        self.declare_parameter("static_map_yaml_path", "")
        self.declare_parameter("publish_period_s", 0.05)
        self.declare_parameter("persist_path", "")
        self.declare_parameter("home_pose_path", "")
        self.declare_parameter("current_pose_path", "")
        self.declare_parameter("traversed_path_path", "")
        self.declare_parameter("persist_current_pose_period_s", 1.0)
        self.declare_parameter("traversed_path_min_translation_m", 0.02)
        self.declare_parameter("traversed_path_min_yaw_rad", 0.03)
        self.declare_parameter("traversed_path_max_poses", 2000)
        self.declare_parameter("max_map_pose_jump_without_initialpose_m", 0.35)
        self.declare_parameter("preserve_map_pose_across_odom_reseed", False)
        self.declare_parameter("load_persisted_transform", False)
        self.declare_parameter("initialize_from_persisted_map_base", True)
        self.declare_parameter("startup_pose_source", "saved_home")
        self.declare_parameter("publish_identity_until_initialized", True)
        self.declare_parameter("reject_initialpose_in_nonfree_map_cell", True)
        self.declare_parameter("occupied_cell_threshold", 65)
        self.declare_parameter("saved_home_defines_odom_origin", True)

        self._map_frame = str(self.get_parameter("map_frame").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._persist_path = Path(str(self.get_parameter("persist_path").value)).expanduser()
        self._home_pose_path = Path(str(self.get_parameter("home_pose_path").value)).expanduser()
        self._current_pose_path = Path(str(self.get_parameter("current_pose_path").value)).expanduser()
        self._traversed_path_path = Path(str(self.get_parameter("traversed_path_path").value)).expanduser()
        self._static_map_yaml_path = str(self.get_parameter("static_map_yaml_path").value)
        self._persist_current_pose_period_s = float(self.get_parameter("persist_current_pose_period_s").value)
        self._traversed_path_min_translation_m = float(self.get_parameter("traversed_path_min_translation_m").value)
        self._traversed_path_min_yaw_rad = float(self.get_parameter("traversed_path_min_yaw_rad").value)
        self._traversed_path_max_poses = int(self.get_parameter("traversed_path_max_poses").value)
        self._max_map_pose_jump_without_initialpose_m = float(
            self.get_parameter("max_map_pose_jump_without_initialpose_m").value
        )
        self._preserve_map_pose_on_odom_reseed = bool(
            self.get_parameter("preserve_map_pose_across_odom_reseed").value
        )
        self._load_persisted = bool(self.get_parameter("load_persisted_transform").value)
        self._initialize_from_persisted_map_base = bool(
            self.get_parameter("initialize_from_persisted_map_base").value
        )
        self._startup_pose_source = str(self.get_parameter("startup_pose_source").value)
        self._publish_identity_until_initialized = bool(self.get_parameter("publish_identity_until_initialized").value)
        self._reject_nonfree_initialpose = bool(self.get_parameter("reject_initialpose_in_nonfree_map_cell").value)
        self._occupied_cell_threshold = int(self.get_parameter("occupied_cell_threshold").value)
        self._saved_home_defines_odom_origin = bool(self.get_parameter("saved_home_defines_odom_origin").value)
        self._require_vslam_health = bool(self.get_parameter("require_vslam_health").value)
        self._static_map: OccupancyGrid | None = None
        self._latest_odom_base: Pose2D | None = None
        self._persisted_map_base_source: str | None = None
        self._persisted_map_base_source_kind: str | None = None
        self._last_persisted_path_pose: Pose2D | None = None
        self._traversed_path_poses: list[PoseStamped] = []
        self._traversed_path_segment = 0
        self._last_current_pose_persist_s = 0.0
        self._vslam_ready = not self._require_vslam_health
        self._vslam_reason = "VSLAM health check disabled" if not self._require_vslam_health else "no VSLAM health received"
        self._odom_reseed_count = 0
        self._localization_fault_count = 0
        self._localization_fault_reason: str | None = None
        self._last_fault_map_pose_jump_m: float | None = None
        self._persisted_map_base = self._load_persisted_map_base() if self._initialize_from_persisted_map_base else None
        self._map_odom = self._load_persisted_transform() if self._load_persisted else None
        self._initialized_from_persisted_map_base = False
        self._last_initialpose_s: float | None = None
        self._state_pub = self.create_publisher(String, str(self.get_parameter("state_topic").value), 10)
        path_qos = QoSProfile(depth=1)
        path_qos.reliability = ReliabilityPolicy.RELIABLE
        path_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._traversed_path_pub = self.create_publisher(
            NavPath,
            str(self.get_parameter("traversed_path_topic").value),
            path_qos,
        )
        self._save_home_srv = self.create_service(Trigger, "~/save_current_pose_as_home", self._on_save_home)
        self._reset_to_home_srv = self.create_service(Trigger, "~/reset_to_saved_home", self._on_reset_to_saved_home)
        self._tf = TransformBroadcaster(self)
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odometry_topic").value),
            self._on_odometry,
            20,
        )
        health_qos = QoSProfile(depth=1)
        health_qos.reliability = ReliabilityPolicy.RELIABLE
        health_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            String,
            str(self.get_parameter("vslam_health_topic").value),
            self._on_vslam_health,
            health_qos,
        )
        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter("static_map_topic").value),
            self._on_static_map,
            map_qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter("initialpose_topic").value),
            self._on_initialpose,
            10,
        )
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        if self._persist_current_pose_period_s > 0.0:
            self.create_timer(self._persist_current_pose_period_s, self._persist_current_pose)
        self.get_logger().info(
            f"SN15 map/odom anchor ready; use RViz 2D Pose Estimate to align {self._base_frame} on the static map"
        )

    def _on_odometry(self, msg: Odometry) -> None:
        previous_map_base = self._current_map_base()
        pose = msg.pose.pose
        odom_base = Pose2D(
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=yaw_from_quaternion_z_w(float(pose.orientation.z), float(pose.orientation.w)),
        )
        self._latest_odom_base = odom_base
        self._try_initialize_from_persisted_map_base()
        self._preserve_map_pose_across_odom_reseed(previous_map_base, odom_base)
        if self._localization_fault_reason is not None:
            self._publish()
            return
        if self._require_vslam_health and not self._vslam_ready:
            self._publish()
            return
        self._persist_current_pose()
        self._maybe_append_traversed_path()

    def _on_vslam_health(self, msg: String) -> None:
        if not self._require_vslam_health:
            self._vslam_ready = True
            self._vslam_reason = "VSLAM health check disabled"
            return
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self._vslam_ready = False
            self._vslam_reason = "VSLAM health JSON is invalid"
            return
        self._vslam_ready = bool(payload.get("ready", False))
        self._vslam_reason = str(payload.get("reason", ""))

    def _on_static_map(self, msg: OccupancyGrid) -> None:
        self._static_map = msg

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        if msg.header.frame_id and msg.header.frame_id != self._map_frame:
            self.get_logger().warn(f"ignoring initialpose in frame {msg.header.frame_id}; expected {self._map_frame}")
            return
        if self._latest_odom_base is None:
            self.get_logger().warn("ignoring initialpose because VSLAM odometry is not available yet")
            return
        pose = msg.pose.pose
        map_base = Pose2D(
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=yaw_from_quaternion_z_w(float(pose.orientation.z), float(pose.orientation.w)),
        )
        if self._reject_nonfree_initialpose:
            map_cell = self._lookup_static_map_cell(map_base.x, map_base.y)
            if map_cell is None:
                self.get_logger().warn(
                    "ignoring initialpose because it is outside the static map: "
                    f"map_base=({map_base.x:.3f}, {map_base.y:.3f})"
                )
                return
            if map_cell < 0 or map_cell >= self._occupied_cell_threshold:
                self.get_logger().warn(
                    "ignoring initialpose because it is not in free static-map space: "
                    f"map_base=({map_base.x:.3f}, {map_base.y:.3f}) cell={map_cell}"
                )
                return
        self._map_odom = map_to_odom_from_pose_estimate(map_base, self._latest_odom_base)
        self._clear_localization_fault()
        self._last_initialpose_s = time()
        self._persist_transform(map_base)
        self._reset_traversed_path_segment("rviz_initialpose", map_base)
        self._persist_current_pose(force=True)
        self._publish()
        self.get_logger().info(
            "map->odom anchor updated from RViz initialpose: "
            f"map_base=({map_base.x:.3f}, {map_base.y:.3f}, {map_base.yaw:.3f}) "
            f"map_odom=({self._map_odom.x:.3f}, {self._map_odom.y:.3f}, {self._map_odom.yaw:.3f})"
        )

    def _on_save_home(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        current_map_base = self._current_map_base()
        if current_map_base is None:
            response.success = False
            response.message = "cannot save home until map->odom anchor and VSLAM odometry are available"
            return response
        if not str(self._home_pose_path):
            response.success = False
            response.message = "home_pose_path parameter is empty"
            return response
        self._persist_home_pose(current_map_base)
        response.success = True
        response.message = (
            "saved current map pose as home: "
            f"x={current_map_base.x:.3f}, y={current_map_base.y:.3f}, yaw={current_map_base.yaw:.3f}"
        )
        self.get_logger().info(response.message)
        return response

    def _on_reset_to_saved_home(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        home_map_base = self._load_home_map_base()
        if home_map_base is None:
            response.success = False
            response.message = "cannot reset to saved home because no valid saved home pose is available"
            return response
        if self._latest_odom_base is None:
            response.success = False
            response.message = "cannot reset to saved home until VSLAM odometry is available"
            return response
        if self._reject_nonfree_initialpose:
            map_cell = self._lookup_static_map_cell(home_map_base.x, home_map_base.y)
            if map_cell is None:
                response.success = False
                response.message = (
                    "cannot reset to saved home because it is outside the static map: "
                    f"x={home_map_base.x:.3f}, y={home_map_base.y:.3f}"
                )
                return response
            if map_cell < 0 or map_cell >= self._occupied_cell_threshold:
                response.success = False
                response.message = (
                    "cannot reset to saved home because it is not in free static-map space: "
                    f"x={home_map_base.x:.3f}, y={home_map_base.y:.3f}, cell={map_cell}"
                )
                return response
        self._map_odom = map_to_odom_from_pose_estimate(home_map_base, self._latest_odom_base)
        self._clear_localization_fault()
        self._persisted_map_base = home_map_base
        self._persisted_map_base_source = str(self._home_pose_path)
        self._persisted_map_base_source_kind = "saved_home"
        self._initialized_from_persisted_map_base = True
        self._last_initialpose_s = time()
        self._persist_transform(home_map_base)
        self._reset_traversed_path_segment("reset_to_saved_home", home_map_base)
        self._persist_current_pose(force=True)
        self._publish()
        response.success = True
        response.message = (
            "reset map pose to saved home: "
            f"x={home_map_base.x:.3f}, y={home_map_base.y:.3f}, yaw={home_map_base.yaw:.3f}"
        )
        self.get_logger().info(
            response.message
            + f" map_odom=({self._map_odom.x:.3f}, {self._map_odom.y:.3f}, {self._map_odom.yaw:.3f})"
        )
        return response

    def _publish(self) -> None:
        transform = self._map_odom
        if transform is None and self._publish_identity_until_initialized:
            transform = Transform2D(0.0, 0.0, 0.0)
        if transform is None:
            self._publish_state()
            return
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.child_frame_id = self._odom_frame
        msg.transform.translation.x = transform.x
        msg.transform.translation.y = transform.y
        msg.transform.translation.z = 0.0
        z, w = quaternion_z_w_from_yaw(transform.yaw)
        msg.transform.rotation.z = z
        msg.transform.rotation.w = w
        self._tf.sendTransform(msg)
        self._publish_state()
        self._publish_traversed_path()

    def _publish_state(self) -> None:
        current_map_base = self._current_map_base()
        payload = {
            "ready": self._map_odom is not None and self._localization_fault_reason is None,
            "map_frame": self._map_frame,
            "odom_frame": self._odom_frame,
            "base_frame": self._base_frame,
            "latest_odom_available": self._latest_odom_base is not None,
            "vslam_ready": self._vslam_ready,
            "vslam_reason": self._vslam_reason,
            "odom_reseed_count": self._odom_reseed_count,
            "localization_faulted": self._localization_fault_reason is not None,
            "localization_fault_count": self._localization_fault_count,
            "localization_fault_reason": self._localization_fault_reason,
            "last_fault_map_pose_jump_m": self._last_fault_map_pose_jump_m,
            "static_map_available": self._static_map is not None,
            "loaded_persisted_transform": self._load_persisted,
            "initialized_from_persisted_map_base": self._initialized_from_persisted_map_base,
            "persisted_map_base_available": self._persisted_map_base is not None,
            "persisted_map_base_source": self._persisted_map_base_source,
            "persisted_map_base_source_kind": self._persisted_map_base_source_kind,
            "startup_pose_source": self._startup_pose_source,
            "saved_home_defines_odom_origin": self._saved_home_defines_odom_origin,
            "current_pose_path": str(self._current_pose_path),
            "traversed_path_path": str(self._traversed_path_path),
            "traversed_path_segment": self._traversed_path_segment,
            "traversed_path_pose_count": len(self._traversed_path_poses),
            "last_initialpose_wall_time_s": self._last_initialpose_s,
            "current_map_base": None
            if current_map_base is None
            else {
                "x_m": current_map_base.x,
                "y_m": current_map_base.y,
                "yaw_rad": current_map_base.yaw,
            },
            "map_to_odom": None
            if self._map_odom is None
            else {"x_m": self._map_odom.x, "y_m": self._map_odom.y, "yaw_rad": self._map_odom.yaw},
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

    def _current_map_base(self) -> Pose2D | None:
        if self._map_odom is None or self._latest_odom_base is None:
            return None
        map_base = compose(
            self._map_odom,
            Transform2D(self._latest_odom_base.x, self._latest_odom_base.y, self._latest_odom_base.yaw),
        )
        return Pose2D(map_base.x, map_base.y, map_base.yaw)

    def _preserve_map_pose_across_odom_reseed(
        self,
        previous_map_base: Pose2D | None,
        odom_base: Pose2D,
    ) -> None:
        if self._map_odom is None or previous_map_base is None:
            return
        projected = compose(self._map_odom, Transform2D(odom_base.x, odom_base.y, odom_base.yaw))
        dx = projected.x - previous_map_base.x
        dy = projected.y - previous_map_base.y
        jump_m = (dx * dx + dy * dy) ** 0.5
        if jump_m <= self._max_map_pose_jump_without_initialpose_m:
            return
        if not self._preserve_map_pose_on_odom_reseed:
            self._localization_fault_count += 1
            self._last_fault_map_pose_jump_m = jump_m
            self._localization_fault_reason = (
                "VSLAM odometry jumped without explicit map alignment: "
                f"projected_jump={jump_m:.3f}m threshold={self._max_map_pose_jump_without_initialpose_m:.3f}m; "
                "motion blocked until reset to saved home or RViz 2D Pose Estimate"
            )
            self._reset_traversed_path_segment("localization_fault", previous_map_base)
            self.get_logger().error(
                "blocked navigation after VSLAM odometry jump instead of rewriting map->odom: "
                f"projected_jump={jump_m:.3f}m previous_map_base=({previous_map_base.x:.3f}, "
                f"{previous_map_base.y:.3f}, {previous_map_base.yaw:.3f}) "
                f"odom_base=({odom_base.x:.3f}, {odom_base.y:.3f}, {odom_base.yaw:.3f}) "
                f"vslam_ready={self._vslam_ready} vslam_reason={self._vslam_reason}"
            )
            return
        self._map_odom = map_to_odom_from_pose_estimate(previous_map_base, odom_base)
        self._odom_reseed_count += 1
        self._persist_transform(previous_map_base)
        self._reset_traversed_path_segment("odom_reseed_continuity", previous_map_base)
        self.get_logger().warn(
            "preserved map-frame base pose across VSLAM odometry reseed: "
            f"projected_jump={jump_m:.3f}m previous_map_base=({previous_map_base.x:.3f}, "
            f"{previous_map_base.y:.3f}, {previous_map_base.yaw:.3f}) "
            f"new_map_odom=({self._map_odom.x:.3f}, {self._map_odom.y:.3f}, {self._map_odom.yaw:.3f}) "
            f"vslam_ready={self._vslam_ready} vslam_reason={self._vslam_reason}"
        )

    def _clear_localization_fault(self) -> None:
        self._localization_fault_reason = None
        self._last_fault_map_pose_jump_m = None

    def _lookup_static_map_cell(self, map_x_m: float, map_y_m: float) -> int | None:
        if self._static_map is None:
            return 0
        info = self._static_map.info
        resolution = float(info.resolution)
        if resolution <= 0.0:
            return None
        origin_x = float(info.origin.position.x)
        origin_y = float(info.origin.position.y)
        cell_x = int((map_x_m - origin_x) / resolution)
        cell_y = int((map_y_m - origin_y) / resolution)
        if cell_x < 0 or cell_y < 0 or cell_x >= int(info.width) or cell_y >= int(info.height):
            return None
        return int(self._static_map.data[cell_y * int(info.width) + cell_x])

    def _load_persisted_transform(self) -> Transform2D | None:
        if not str(self._persist_path) or not self._persist_path.exists():
            return None
        try:
            payload = json.loads(self._persist_path.read_text(encoding="utf-8"))
            transform = payload.get("map_to_odom", {})
            return Transform2D(float(transform["x_m"]), float(transform["y_m"]), float(transform["yaw_rad"]))
        except Exception as exc:
            self.get_logger().warn(f"ignoring invalid persisted map/odom anchor {self._persist_path}: {exc}")
            return None

    def _load_persisted_map_base(self) -> Pose2D | None:
        for source in self._startup_pose_source_order():
            if source == "saved_home":
                home_pose = self._load_home_map_base()
                if home_pose is not None:
                    self._persisted_map_base_source = str(self._home_pose_path)
                    self._persisted_map_base_source_kind = "saved_home"
                    return home_pose
                continue
            if source == "current_pose":
                current_pose = self._load_pose_file(self._current_pose_path, "current pose")
                if current_pose is not None:
                    self._persisted_map_base_source = str(self._current_pose_path)
                    self._persisted_map_base_source_kind = "current_pose"
                    return current_pose
                continue
            if source == "map_odom_anchor":
                map_base = self._load_map_base_from_anchor_file()
                if map_base is not None:
                    return map_base
                continue
            self.get_logger().warn(f"ignoring unknown startup pose source: {source}")
        return None

    def _startup_pose_source_order(self) -> list[str]:
        return startup_pose_source_order(
            self._startup_pose_source,
            saved_home_defines_odom_origin=self._saved_home_defines_odom_origin,
        )

    def _load_map_base_from_anchor_file(self) -> Pose2D | None:
        if not str(self._persist_path) or not self._persist_path.exists():
            return None
        try:
            payload = json.loads(self._persist_path.read_text(encoding="utf-8"))
            map_base = payload.get("map_base", {})
            self._persisted_map_base_source = str(self._persist_path)
            self._persisted_map_base_source_kind = "map_odom_anchor"
            return Pose2D(float(map_base["x_m"]), float(map_base["y_m"]), float(map_base["yaw_rad"]))
        except Exception as exc:
            self.get_logger().warn(f"ignoring invalid persisted map-base pose {self._persist_path}: {exc}")
            return None

    def _load_home_map_base(self) -> Pose2D | None:
        return self._load_pose_file(self._home_pose_path, "saved home pose")

    def _load_pose_file(self, path: Path, label: str) -> Pose2D | None:
        if not str(path) or not path.exists():
            return None
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
            frame_id = str(payload.get("frame_id") or self._map_frame)
            if frame_id != self._map_frame:
                self.get_logger().warn(
                    f"ignoring {label} in frame {frame_id}; expected {self._map_frame}: {path}"
                )
                return None
            pose = payload.get("pose", {})
            return Pose2D(float(pose["x_m"]), float(pose["y_m"]), float(pose["yaw_rad"]))
        except Exception as exc:
            self.get_logger().warn(f"ignoring invalid {label} {path}: {exc}")
            return None

    def _try_initialize_from_persisted_map_base(self) -> None:
        if self._map_odom is not None or self._persisted_map_base is None or self._latest_odom_base is None:
            return
        if self._reject_nonfree_initialpose:
            map_cell = self._lookup_static_map_cell(self._persisted_map_base.x, self._persisted_map_base.y)
            if map_cell is None or map_cell < 0 or map_cell >= self._occupied_cell_threshold:
                self.get_logger().warn(
                    "not initializing from persisted map-base pose because it is not in free static-map space: "
                    f"map_base=({self._persisted_map_base.x:.3f}, {self._persisted_map_base.y:.3f}) cell={map_cell}"
                )
                self._persisted_map_base = None
                return
        if persisted_pose_defines_odom_origin(
            self._persisted_map_base_source_kind,
            saved_home_defines_odom_origin=self._saved_home_defines_odom_origin,
        ):
            self._map_odom = Transform2D(
                self._persisted_map_base.x,
                self._persisted_map_base.y,
                self._persisted_map_base.yaw,
            )
        else:
            self._map_odom = map_to_odom_from_pose_estimate(self._persisted_map_base, self._latest_odom_base)
        self._initialized_from_persisted_map_base = True
        self._publish()
        self.get_logger().info(
            "map->odom anchor initialized from persisted map-base pose: "
            f"map_base=({self._persisted_map_base.x:.3f}, {self._persisted_map_base.y:.3f}, "
            f"{self._persisted_map_base.yaw:.3f}) "
            f"map_odom=({self._map_odom.x:.3f}, {self._map_odom.y:.3f}, {self._map_odom.yaw:.3f}) "
            f"source={self._persisted_map_base_source_kind} "
            f"saved_home_defines_odom_origin={self._saved_home_defines_odom_origin}"
        )

    def _persist_transform(self, map_base: Pose2D) -> None:
        if self._map_odom is None or not str(self._persist_path):
            return
        self._persist_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "format": "sn15_map_odom_anchor_v1",
            "updated_wall_time_s": time(),
            "map_frame": self._map_frame,
            "odom_frame": self._odom_frame,
            "base_frame": self._base_frame,
            "map_base": {"x_m": map_base.x, "y_m": map_base.y, "yaw_rad": map_base.yaw},
            "odom_base_at_update": None
            if self._latest_odom_base is None
            else {
                "x_m": self._latest_odom_base.x,
                "y_m": self._latest_odom_base.y,
                "yaw_rad": self._latest_odom_base.yaw,
            },
            "map_to_odom": {"x_m": self._map_odom.x, "y_m": self._map_odom.y, "yaw_rad": self._map_odom.yaw},
        }
        self._persist_path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")

    def _persist_home_pose(self, map_base: Pose2D) -> None:
        self._home_pose_path.parent.mkdir(parents=True, exist_ok=True)
        self._home_pose_path.write_text(
            json.dumps(
                self._pose_payload(map_base, "home", "sn15_map_odom_anchor_save_current_pose_as_home"),
                indent=2,
                sort_keys=True,
            )
            + "\n",
            encoding="utf-8",
        )

    def _persist_current_pose(self, *, force: bool = False) -> None:
        current_map_base = self._current_map_base()
        if current_map_base is None or not str(self._current_pose_path):
            return
        now_s = time()
        if (
            not force
            and
            self._persist_current_pose_period_s > 0.0
            and now_s - self._last_current_pose_persist_s < self._persist_current_pose_period_s
        ):
            return
        self._current_pose_path.parent.mkdir(parents=True, exist_ok=True)
        payload = self._pose_payload(current_map_base, "current", "sn15_map_odom_anchor_current_pose")
        payload["wall_time_s"] = now_s
        payload["odom_base_at_update"] = None
        if self._latest_odom_base is not None:
            payload["odom_base_at_update"] = {
                "x_m": self._latest_odom_base.x,
                "y_m": self._latest_odom_base.y,
                "yaw_rad": self._latest_odom_base.yaw,
            }
        self._current_pose_path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        self._last_current_pose_persist_s = now_s

    def _maybe_append_traversed_path(self) -> None:
        current_map_base = self._current_map_base()
        if current_map_base is None or not str(self._traversed_path_path):
            return
        if self._last_persisted_path_pose is not None:
            dx = current_map_base.x - self._last_persisted_path_pose.x
            dy = current_map_base.y - self._last_persisted_path_pose.y
            dyaw = abs(current_map_base.yaw - self._last_persisted_path_pose.yaw)
            dyaw = min(dyaw, abs(6.283185307179586 - dyaw))
            if (dx * dx + dy * dy) ** 0.5 < self._traversed_path_min_translation_m and dyaw < self._traversed_path_min_yaw_rad:
                return
        self._traversed_path_path.parent.mkdir(parents=True, exist_ok=True)
        payload = self._pose_payload(current_map_base, "path_pose", "sn15_map_odom_anchor_traversed_path")
        payload["wall_time_s"] = time()
        if self._latest_odom_base is not None:
            payload["odom_base"] = {
                "x_m": self._latest_odom_base.x,
                "y_m": self._latest_odom_base.y,
                "yaw_rad": self._latest_odom_base.yaw,
            }
        with self._traversed_path_path.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(payload, sort_keys=True) + "\n")
        self._last_persisted_path_pose = current_map_base
        self._append_live_traversed_pose(current_map_base)
        self._publish_traversed_path()

    def _reset_traversed_path_segment(self, reason: str, map_base: Pose2D) -> None:
        self._traversed_path_segment += 1
        self._last_persisted_path_pose = None
        self._traversed_path_poses = []
        self._append_live_traversed_pose(map_base)
        self._publish_traversed_path()
        if str(self._traversed_path_path):
            self._traversed_path_path.parent.mkdir(parents=True, exist_ok=True)
            payload = self._pose_payload(map_base, "path_segment_reset", "sn15_map_odom_anchor_traversed_path")
            payload["wall_time_s"] = time()
            payload["segment"] = self._traversed_path_segment
            payload["reason"] = reason
            if self._latest_odom_base is not None:
                payload["odom_base"] = {
                    "x_m": self._latest_odom_base.x,
                    "y_m": self._latest_odom_base.y,
                    "yaw_rad": self._latest_odom_base.yaw,
                }
            with self._traversed_path_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(payload, sort_keys=True) + "\n")

    def _append_live_traversed_pose(self, map_base: Pose2D) -> None:
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self._map_frame
        pose.pose.position.x = map_base.x
        pose.pose.position.y = map_base.y
        pose.pose.position.z = 0.0
        z, w = quaternion_z_w_from_yaw(map_base.yaw)
        pose.pose.orientation.z = z
        pose.pose.orientation.w = w
        self._traversed_path_poses.append(pose)
        if self._traversed_path_max_poses > 0 and len(self._traversed_path_poses) > self._traversed_path_max_poses:
            self._traversed_path_poses = self._traversed_path_poses[-self._traversed_path_max_poses :]

    def _publish_traversed_path(self) -> None:
        msg = NavPath()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.poses = list(self._traversed_path_poses)
        self._traversed_path_pub.publish(msg)

    def _pose_payload(self, map_base: Pose2D, label: str, source: str) -> dict:
        payload = {
            "format": "sn15_static_map_home_pose_v1",
            "frame_id": self._map_frame,
            "label": label,
            "map_yaml": self._static_map_yaml_path,
            "pose": {
                "x_m": map_base.x,
                "y_m": map_base.y,
                "yaw_rad": map_base.yaw,
                "yaw_deg": map_base.yaw * 180.0 / 3.141592653589793,
            },
            "source": source,
            "updated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        }
        return payload


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MapOdomAnchor()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
