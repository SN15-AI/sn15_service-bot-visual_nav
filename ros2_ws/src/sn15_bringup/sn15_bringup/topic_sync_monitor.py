from __future__ import annotations

import json
from math import atan2
from time import monotonic
from typing import Any

from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Imu, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class _TopicSample:
    def __init__(self, *, has_header: bool) -> None:
        self.has_header = has_header
        self.received_wall_s: float | None = None
        self.previous_received_wall_s: float | None = None
        self.stamp_s: float | None = None
        self.frame_id: str | None = None
        self.payload: dict[str, Any] | None = None

    def update(self, msg: Any, *, payload: dict[str, Any] | None = None) -> None:
        now_s = monotonic()
        self.previous_received_wall_s = self.received_wall_s
        self.received_wall_s = now_s
        self.payload = payload
        if self.has_header and hasattr(msg, "header"):
            header = msg.header
            self.stamp_s = _stamp_to_float(header.stamp)
            self.frame_id = str(header.frame_id)

    def to_dict(self, node: Node, topic: str, stale_timeout_s: float) -> dict[str, Any]:
        now_wall_s = monotonic()
        wall_age_s = None if self.received_wall_s is None else now_wall_s - self.received_wall_s
        stamp_age_s = None
        if self.stamp_s is not None:
            now_ros_s = node.get_clock().now().nanoseconds / 1_000_000_000.0
            stamp_age_s = now_ros_s - self.stamp_s
        rate_hz = None
        if self.received_wall_s is not None and self.previous_received_wall_s is not None:
            gap_s = self.received_wall_s - self.previous_received_wall_s
            if gap_s > 0.0:
                rate_hz = 1.0 / gap_s
        publishers = len(node.get_publishers_info_by_topic(topic))
        subscribers = len(node.get_subscriptions_info_by_topic(topic))
        ready = self.received_wall_s is not None and (wall_age_s is None or wall_age_s <= stale_timeout_s)
        data: dict[str, Any] = {
            "ready": ready,
            "publishers": publishers,
            "subscribers": subscribers,
            "wall_age_s": _round(wall_age_s),
            "stamp_age_s": _round(stamp_age_s),
            "rate_hz": _round(rate_hz),
            "frame_id": self.frame_id,
        }
        if self.payload is not None:
            data["payload"] = self.payload
        return data


class TopicSyncMonitor(Node):
    def __init__(self) -> None:
        super().__init__("sn15_topic_sync_monitor")
        self.declare_parameter("publish_period_s", 1.0)
        self.declare_parameter("stale_timeout_s", 0.75)
        self.declare_parameter("monitor_camera_topics", False)
        self.declare_parameter("monitor_raw_depth_topic", False)
        self.declare_parameter("slam_pose_stale_timeout_s", 5.0)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        self._topics: dict[str, _TopicSample] = {}
        self._state_pub = self.create_publisher(String, "~/state", 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=True)

        self._subscribe_header_topic("/scan", LaserScan)
        self._subscribe_header_topic("/oak/rgbd/scan", LaserScan)
        self._subscribe_header_topic("/visual_slam/tracking/odometry", Odometry)
        self._subscribe_header_topic("/sn15_vslam_gate/odometry", Odometry)
        self._subscribe_header_topic("/sn15/static_map", OccupancyGrid)
        self._subscribe_header_topic("/pose", PoseWithCovarianceStamped)
        self._subscribe_header_topic("/amcl_pose", PoseWithCovarianceStamped)
        self._subscribe_json_state("/sn15_vslam_gate/health")
        self._subscribe_json_state("/sn15_map_odom_anchor/state")
        self._subscribe_json_state("/sn15_depth_scan_projector/state")
        self._subscribe_json_state("/sn15_scan_agreement_monitor/state")

        if bool(self.get_parameter("monitor_camera_topics").value):
            self._subscribe_header_topic("/oak/left/image_raw", Image)
            self._subscribe_header_topic("/oak/right/image_raw", Image)
            self._subscribe_header_topic("/oak/imu/data", Imu)
            self._subscribe_header_topic("/sn15_vslam/left/image_mono", Image)
            self._subscribe_header_topic("/sn15_vslam/right/image_mono", Image)
        if bool(self.get_parameter("monitor_raw_depth_topic").value):
            self._subscribe_header_topic("/oak/stereo/image_raw", Image)

        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info("SN15 topic sync monitor started")

    def _subscribe_header_topic(self, topic: str, msg_type: type[Any]) -> None:
        self._topics[topic] = _TopicSample(has_header=True)
        self.create_subscription(
            msg_type,
            topic,
            lambda msg, topic=topic: self._topics[topic].update(msg),
            qos_profile_sensor_data,
        )

    def _subscribe_json_state(self, topic: str) -> None:
        self._topics[topic] = _TopicSample(has_header=False)
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE
        self.create_subscription(String, topic, lambda msg, topic=topic: self._on_json(topic, msg), qos)

    def _on_json(self, topic: str, msg: String) -> None:
        payload: dict[str, Any]
        try:
            raw = json.loads(msg.data)
            payload = raw if isinstance(raw, dict) else {"value": raw}
        except json.JSONDecodeError:
            payload = {"raw": msg.data[:200], "parse_error": True}
        self._topics[topic].update(msg, payload=payload)

    def _publish(self) -> None:
        stale_timeout_s = float(self.get_parameter("stale_timeout_s").value)
        topics = {
            topic: sample.to_dict(self, topic, stale_timeout_s)
            for topic, sample in sorted(self._topics.items())
        }
        tf_state = {
            "map_to_odom": self._lookup_tf(
                str(self.get_parameter("map_frame").value),
                str(self.get_parameter("odom_frame").value),
            ),
            "map_to_base": self._lookup_tf(
                str(self.get_parameter("map_frame").value),
                str(self.get_parameter("base_frame").value),
            ),
            "odom_to_base": self._lookup_tf(
                str(self.get_parameter("odom_frame").value),
                str(self.get_parameter("base_frame").value),
            ),
        }
        payload = {
            "status": self._status(topics, tf_state),
            "topics": topics,
            "tf": tf_state,
            "localization": self._localization_summary(topics, tf_state),
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        self._log_summary(payload)

    def _lookup_tf(self, target: str, source: str) -> dict[str, Any]:
        try:
            transform = self._tf_buffer.lookup_transform(
                target,
                source,
                Time(),
                timeout=Duration(seconds=0.02),
            )
        except TransformException as exc:
            return {"ready": False, "error": str(exc)}
        stamp_s = _stamp_to_float(transform.header.stamp)
        now_ros_s = self.get_clock().now().nanoseconds / 1_000_000_000.0
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = _yaw_from_quaternion(float(rotation.z), float(rotation.w))
        return {
            "ready": True,
            "stamp_age_s": _round(now_ros_s - stamp_s),
            "x_m": _round(float(translation.x)),
            "y_m": _round(float(translation.y)),
            "yaw_rad": _round(yaw),
        }

    def _status(self, topics: dict[str, dict[str, Any]], tf_state: dict[str, dict[str, Any]]) -> str:
        required_topics = [
            "/scan",
            "/sn15_vslam_gate/odometry",
            "/sn15_vslam_gate/health",
        ]
        missing = [
            topic for topic in required_topics
            if not bool(topics.get(topic, {}).get("ready", False))
        ]
        has_scan_localization = self._has_slam_toolbox_localization() or self._has_amcl_localization()
        has_anchor = bool(topics.get("/sn15_map_odom_anchor/state", {}).get("ready", False))
        if not has_scan_localization and not has_anchor:
            missing.append("/sn15_map_odom_anchor/state_or_scan_localization")
        if missing:
            return "missing_or_stale_required_topics"
        if not bool(tf_state["odom_to_base"].get("ready", False)):
            return "missing_odom_to_base_tf"
        if not bool(tf_state["map_to_base"].get("ready", False)):
            return "missing_map_to_base_tf"
        if (
            has_scan_localization
            and not has_anchor
            and not bool(tf_state["map_to_odom"].get("ready", False))
            and not self._scan_localization_pose_ready(topics)
        ):
            return "scan_localization_pose_stale"
        return "healthy"

    def _localization_summary(
        self,
        topics: dict[str, dict[str, Any]],
        tf_state: dict[str, dict[str, Any]],
    ) -> dict[str, Any]:
        anchor_payload = topics.get("/sn15_map_odom_anchor/state", {}).get("payload")
        vslam_payload = topics.get("/sn15_vslam_gate/health", {}).get("payload")
        summary: dict[str, Any] = {}
        if isinstance(anchor_payload, dict):
            summary["anchor_source"] = anchor_payload.get("persisted_map_base_source_kind")
            summary["anchor_ready"] = anchor_payload.get("ready")
            summary["current_map_base"] = anchor_payload.get("current_map_base")
            summary["localization_fault_reason"] = anchor_payload.get("localization_fault_reason")
            summary["last_initialpose_wall_time_s"] = anchor_payload.get("last_initialpose_wall_time_s")
        if isinstance(vslam_payload, dict):
            summary["vslam_ready"] = vslam_payload.get("ready")
            summary["vslam_reason"] = vslam_payload.get("reason")
            summary["vslam_consecutive_valid"] = vslam_payload.get("consecutive_valid")
        has_amcl = self._has_amcl_localization()
        has_slam_toolbox = self._has_slam_toolbox_localization()
        pose_topic = "/amcl_pose" if has_amcl else "/pose"
        scan_pose = topics.get(pose_topic, {})
        summary["continuous_scan_localization"] = has_amcl or has_slam_toolbox
        summary["scan_localization_pose_topic"] = pose_topic
        summary["scan_localization_pose_ready"] = self._scan_localization_pose_ready(topics)
        summary["scan_localization_pose_age_s"] = scan_pose.get("wall_age_s")
        summary["scan_localization_tf_ready"] = bool(tf_state["map_to_odom"].get("ready", False))
        if has_amcl:
            summary["map_odom_authority"] = "amcl"
        elif has_slam_toolbox:
            summary["map_odom_authority"] = "slam_toolbox"
        elif isinstance(anchor_payload, dict):
            summary["map_odom_authority"] = "sn15_map_odom_anchor"
        return summary

    def _has_slam_toolbox_localization(self) -> bool:
        return any(
            getattr(info, "node_name", "") == "slam_toolbox"
            for info in self.get_publishers_info_by_topic("/pose")
        )

    def _has_amcl_localization(self) -> bool:
        return any(
            getattr(info, "node_name", "") == "amcl"
            for info in self.get_publishers_info_by_topic("/amcl_pose")
        )

    def _scan_localization_pose_ready(self, topics: dict[str, dict[str, Any]]) -> bool:
        pose_topic = "/amcl_pose" if self._has_amcl_localization() else "/pose"
        if pose_topic == "/pose" and not self._has_slam_toolbox_localization():
            return False
        pose = topics.get(pose_topic, {})
        wall_age_s = pose.get("wall_age_s")
        return wall_age_s is not None and float(wall_age_s) <= float(
            self.get_parameter("slam_pose_stale_timeout_s").value
        )

    def _log_summary(self, payload: dict[str, Any]) -> None:
        topics = payload["topics"]
        tf_state = payload["tf"]
        loc = payload["localization"]

        def topic_text(topic: str) -> str:
            data = topics.get(topic, {})
            return (
                f"{topic}:pub={data.get('publishers')} sub={data.get('subscribers')} "
                f"age={data.get('wall_age_s')} stamp_age={data.get('stamp_age_s')} "
                f"hz={data.get('rate_hz')}"
            )

        self.get_logger().info(
            "topic sync "
            f"status={payload['status']} "
            f"{topic_text('/scan')} "
            f"{topic_text('/oak/rgbd/scan')} "
            f"{topic_text('/sn15_vslam_gate/odometry')} "
            f"map_odom={tf_state['map_to_odom']} "
            f"map_base={tf_state['map_to_base']} "
            f"anchor_source={loc.get('anchor_source')} "
            f"scan_localization={loc.get('continuous_scan_localization')} "
            f"slam_pose_age={loc.get('scan_localization_pose_age_s')}"
        )


def _stamp_to_float(stamp: TimeMsg) -> float:
    return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0


def _round(value: float | None) -> float | None:
    if value is None:
        return None
    return round(float(value), 3)


def _yaw_from_quaternion(z: float, w: float) -> float:
    return atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TopicSyncMonitor()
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
