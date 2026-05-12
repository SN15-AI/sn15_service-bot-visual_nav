from __future__ import annotations

import json
from pathlib import Path
from time import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from sn15_bringup.map_odom_anchor_core import (
    Pose2D,
    Transform2D,
    map_to_odom_from_pose_estimate,
    quaternion_z_w_from_yaw,
    yaw_from_quaternion_z_w,
)


class MapOdomAnchor(Node):
    def __init__(self) -> None:
        super().__init__("sn15_map_odom_anchor")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("initialpose_topic", "/initialpose")
        self.declare_parameter("odometry_topic", "/sn15_vslam_gate/odometry")
        self.declare_parameter("static_map_topic", "/sn15/static_map")
        self.declare_parameter("state_topic", "~/state")
        self.declare_parameter("publish_period_s", 0.05)
        self.declare_parameter("persist_path", "")
        self.declare_parameter("load_persisted_transform", False)
        self.declare_parameter("initialize_from_persisted_map_base", True)
        self.declare_parameter("publish_identity_until_initialized", True)
        self.declare_parameter("reject_initialpose_in_nonfree_map_cell", True)
        self.declare_parameter("occupied_cell_threshold", 65)

        self._map_frame = str(self.get_parameter("map_frame").value)
        self._odom_frame = str(self.get_parameter("odom_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._persist_path = Path(str(self.get_parameter("persist_path").value)).expanduser()
        self._load_persisted = bool(self.get_parameter("load_persisted_transform").value)
        self._initialize_from_persisted_map_base = bool(
            self.get_parameter("initialize_from_persisted_map_base").value
        )
        self._publish_identity_until_initialized = bool(self.get_parameter("publish_identity_until_initialized").value)
        self._reject_nonfree_initialpose = bool(self.get_parameter("reject_initialpose_in_nonfree_map_cell").value)
        self._occupied_cell_threshold = int(self.get_parameter("occupied_cell_threshold").value)
        self._static_map: OccupancyGrid | None = None
        self._latest_odom_base: Pose2D | None = None
        self._persisted_map_base = self._load_persisted_map_base() if self._initialize_from_persisted_map_base else None
        self._map_odom = self._load_persisted_transform() if self._load_persisted else None
        self._initialized_from_persisted_map_base = False
        self._last_initialpose_s: float | None = None
        self._state_pub = self.create_publisher(String, str(self.get_parameter("state_topic").value), 10)
        self._tf = TransformBroadcaster(self)
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odometry_topic").value),
            self._on_odometry,
            20,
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
        self.get_logger().info(
            f"SN15 map/odom anchor ready; use RViz 2D Pose Estimate to align {self._base_frame} on the static map"
        )

    def _on_odometry(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        self._latest_odom_base = Pose2D(
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=yaw_from_quaternion_z_w(float(pose.orientation.z), float(pose.orientation.w)),
        )
        self._try_initialize_from_persisted_map_base()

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
        self._last_initialpose_s = time()
        self._persist_transform(map_base)
        self._publish()
        self.get_logger().info(
            "map->odom anchor updated from RViz initialpose: "
            f"map_base=({map_base.x:.3f}, {map_base.y:.3f}, {map_base.yaw:.3f}) "
            f"map_odom=({self._map_odom.x:.3f}, {self._map_odom.y:.3f}, {self._map_odom.yaw:.3f})"
        )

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

    def _publish_state(self) -> None:
        payload = {
            "ready": self._map_odom is not None,
            "map_frame": self._map_frame,
            "odom_frame": self._odom_frame,
            "base_frame": self._base_frame,
            "latest_odom_available": self._latest_odom_base is not None,
            "static_map_available": self._static_map is not None,
            "loaded_persisted_transform": self._load_persisted,
            "initialized_from_persisted_map_base": self._initialized_from_persisted_map_base,
            "persisted_map_base_available": self._persisted_map_base is not None,
            "last_initialpose_wall_time_s": self._last_initialpose_s,
            "map_to_odom": None
            if self._map_odom is None
            else {"x_m": self._map_odom.x, "y_m": self._map_odom.y, "yaw_rad": self._map_odom.yaw},
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))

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
        if not str(self._persist_path) or not self._persist_path.exists():
            return None
        try:
            payload = json.loads(self._persist_path.read_text(encoding="utf-8"))
            map_base = payload.get("map_base", {})
            return Pose2D(float(map_base["x_m"]), float(map_base["y_m"]), float(map_base["yaw_rad"]))
        except Exception as exc:
            self.get_logger().warn(f"ignoring invalid persisted map-base pose {self._persist_path}: {exc}")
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
        self._map_odom = map_to_odom_from_pose_estimate(self._persisted_map_base, self._latest_odom_base)
        self._initialized_from_persisted_map_base = True
        self._publish()
        self.get_logger().info(
            "map->odom anchor initialized from persisted map-base pose: "
            f"map_base=({self._persisted_map_base.x:.3f}, {self._persisted_map_base.y:.3f}, "
            f"{self._persisted_map_base.yaw:.3f}) "
            f"map_odom=({self._map_odom.x:.3f}, {self._map_odom.y:.3f}, {self._map_odom.yaw:.3f})"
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
