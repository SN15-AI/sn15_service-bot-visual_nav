#!/usr/bin/env python3
"""Live SN15 VSLAM/map drift monitor.

Records pose, VSLAM status, command velocity, and OAK image quality metrics
while a navigation test is running. It intentionally does not publish commands.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
import tf2_ros


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _angle_delta(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _pose2d_from_odom(msg: Odometry) -> dict[str, float]:
    pose = msg.pose.pose
    quat = pose.orientation
    return {
        "x": float(pose.position.x),
        "y": float(pose.position.y),
        "yaw": _yaw_from_quat(float(quat.x), float(quat.y), float(quat.z), float(quat.w)),
    }


def _image_to_array(msg: Image) -> np.ndarray | None:
    height = int(msg.height)
    width = int(msg.width)
    if height <= 0 or width <= 0:
        return None
    data = np.frombuffer(msg.data, dtype=np.uint8)
    encoding = msg.encoding.lower()
    try:
        if encoding in ("mono8", "8uc1"):
            return data.reshape((height, int(msg.step)))[:, :width]
        if encoding in ("rgb8", "bgr8"):
            channels = 3
            image = data.reshape((height, int(msg.step)))[:, : width * channels]
            image = image.reshape((height, width, channels))
            if encoding == "rgb8":
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            return image
        if encoding in ("rgba8", "bgra8"):
            channels = 4
            image = data.reshape((height, int(msg.step)))[:, : width * channels]
            image = image.reshape((height, width, channels))
            code = cv2.COLOR_RGBA2BGR if encoding == "rgba8" else cv2.COLOR_BGRA2BGR
            return cv2.cvtColor(image, code)
    except ValueError:
        return None
    return None


class DelocalizationMonitor(Node):
    def __init__(self, out_dir: Path, sample_hz: float, image_period_s: float) -> None:
        super().__init__("sn15_delocalization_monitor")
        self.out_dir = out_dir
        self.frame_dir = out_dir / "frames"
        self.frame_dir.mkdir(parents=True, exist_ok=True)
        self.jsonl = (out_dir / "samples.jsonl").open("a", encoding="utf-8")
        self.image_period_s = image_period_s
        self._orb = cv2.ORB_create(nfeatures=1000)
        self._last_image_metric_s = 0.0
        self._last_snapshot_s = 0.0
        self._last_left: np.ndarray | None = None
        self._last_right: np.ndarray | None = None
        self._last_left_metrics: dict[str, Any] = {}
        self._last_right_metrics: dict[str, Any] = {}
        self._last_vslam_status: dict[str, Any] = {}
        self._last_gate_health: dict[str, Any] = {}
        self._last_anchor_state: str = ""
        self._last_cmd: dict[str, float] = {"linear_x": 0.0, "angular_z": 0.0}
        self._last_goal: dict[str, Any] | None = None
        self._latest_raw_odom: dict[str, float] | None = None
        self._latest_gated_odom: dict[str, float] | None = None
        self._baseline_map_pose: dict[str, float] | None = None
        self._last_map_pose: dict[str, float] | None = None
        self._last_sample_time: float | None = None
        self._goal_count = 0

        reliable = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        transient = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(VisualSlamStatus, "/visual_slam/status", self._on_vslam_status, reliable)
        self.create_subscription(String, "/sn15_vslam_gate/health", self._on_gate_health, transient)
        self.create_subscription(String, "/sn15_map_odom_anchor/state", self._on_anchor_state, transient)
        self.create_subscription(Odometry, "/visual_slam/tracking/odometry", self._on_raw_odom, reliable)
        self.create_subscription(Odometry, "/sn15_vslam_gate/odometry", self._on_gated_odom, reliable)
        self.create_subscription(Twist, "/cmd_vel_nav", self._on_cmd, reliable)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, reliable)
        self.create_subscription(Image, "/oak/left/image_raw", lambda m: self._on_image("left", m), image_qos)
        self.create_subscription(Image, "/oak/right/image_raw", lambda m: self._on_image("right", m), image_qos)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(1.0 / sample_hz, self._sample)
        self.get_logger().info(f"SN15 delocalization monitor writing to {out_dir}")

    def _on_vslam_status(self, msg: VisualSlamStatus) -> None:
        self._last_vslam_status = {
            "stamp": time.time(),
            "vo_state": int(msg.vo_state),
            "callback_s": float(msg.node_callback_execution_time),
            "track_s": float(msg.track_execution_time),
            "track_mean_s": float(msg.track_execution_time_mean),
            "track_max_s": float(msg.track_execution_time_max),
        }

    def _on_gate_health(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            payload = {"ready": False, "reason": "invalid JSON", "raw": msg.data}
        payload["stamp"] = time.time()
        self._last_gate_health = payload

    def _on_anchor_state(self, msg: String) -> None:
        self._last_anchor_state = msg.data

    def _on_raw_odom(self, msg: Odometry) -> None:
        self._latest_raw_odom = _pose2d_from_odom(msg)

    def _on_gated_odom(self, msg: Odometry) -> None:
        self._latest_gated_odom = _pose2d_from_odom(msg)

    def _on_cmd(self, msg: Twist) -> None:
        self._last_cmd = {"linear_x": float(msg.linear.x), "angular_z": float(msg.angular.z)}

    def _on_goal(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self._goal_count += 1
        self._last_goal = {
            "count": self._goal_count,
            "stamp": time.time(),
            "x": float(msg.pose.position.x),
            "y": float(msg.pose.position.y),
            "yaw": _yaw_from_quat(float(q.x), float(q.y), float(q.z), float(q.w)),
        }
        self.get_logger().info(
            "goal #%d received: x=%.3f y=%.3f yaw=%.1fdeg"
            % (self._goal_count, self._last_goal["x"], self._last_goal["y"], math.degrees(self._last_goal["yaw"]))
        )

    def _on_image(self, side: str, msg: Image) -> None:
        now = time.time()
        image = _image_to_array(msg)
        if image is None:
            return
        if side == "left":
            self._last_left = image.copy()
        else:
            self._last_right = image.copy()
        if now - self._last_image_metric_s < self.image_period_s:
            return
        metrics = self._image_metrics(image, msg.encoding)
        metrics["stamp"] = now
        metrics["encoding"] = msg.encoding
        metrics["width"] = int(msg.width)
        metrics["height"] = int(msg.height)
        if side == "left":
            self._last_left_metrics = metrics
        else:
            self._last_right_metrics = metrics
        self._last_image_metric_s = now

    def _image_metrics(self, image: np.ndarray, encoding: str) -> dict[str, Any]:
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        keypoints = self._orb.detect(gray, None)
        return {
            "mean": round(float(gray.mean()), 2),
            "std": round(float(gray.std()), 2),
            "lap_var": round(float(cv2.Laplacian(gray, cv2.CV_64F).var()), 2),
            "orb_keypoints": int(len(keypoints)),
        }

    def _map_pose(self) -> dict[str, float] | None:
        try:
            transform = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        return {
            "x": float(t.x),
            "y": float(t.y),
            "yaw": _yaw_from_quat(float(q.x), float(q.y), float(q.z), float(q.w)),
        }

    def _sample(self) -> None:
        now = time.time()
        map_pose = self._map_pose()
        if map_pose is not None and self._baseline_map_pose is None:
            self._baseline_map_pose = dict(map_pose)

        map_speed = 0.0
        yaw_rate = 0.0
        if map_pose is not None and self._last_map_pose is not None and self._last_sample_time is not None:
            dt = max(1e-3, now - self._last_sample_time)
            dx = map_pose["x"] - self._last_map_pose["x"]
            dy = map_pose["y"] - self._last_map_pose["y"]
            map_speed = math.hypot(dx, dy) / dt
            yaw_rate = abs(_angle_delta(map_pose["yaw"], self._last_map_pose["yaw"])) / dt

        distance_from_start = None
        if map_pose is not None and self._baseline_map_pose is not None:
            distance_from_start = math.hypot(
                map_pose["x"] - self._baseline_map_pose["x"],
                map_pose["y"] - self._baseline_map_pose["y"],
            )

        anomalies = self._anomalies(map_pose, map_speed, yaw_rate)
        sample = {
            "stamp": now,
            "iso_time": datetime.fromtimestamp(now).isoformat(timespec="milliseconds"),
            "map_pose": map_pose,
            "distance_from_start_m": None if distance_from_start is None else round(distance_from_start, 4),
            "map_speed_mps": round(map_speed, 4),
            "map_yaw_rate_radps": round(yaw_rate, 4),
            "raw_vslam_odom": self._latest_raw_odom,
            "gated_odom": self._latest_gated_odom,
            "cmd_vel_nav": self._last_cmd,
            "vslam_status": self._last_vslam_status,
            "vslam_gate": self._last_gate_health,
            "anchor_state": self._last_anchor_state,
            "last_goal": self._last_goal,
            "left_image": self._last_left_metrics,
            "right_image": self._last_right_metrics,
            "anomalies": anomalies,
        }
        if anomalies:
            sample["snapshots"] = self._save_snapshots(now, anomalies)
            self.get_logger().warn(" | ".join(anomalies))
        else:
            pose_text = "no_tf" if map_pose is None else "x=%.2f y=%.2f yaw=%.1fdeg" % (
                map_pose["x"],
                map_pose["y"],
                math.degrees(map_pose["yaw"]),
            )
            gate = self._last_gate_health.get("reason", "")
            keypoints = self._last_left_metrics.get("orb_keypoints", "?")
            self.get_logger().info(
                f"pose={pose_text} speed={map_speed:.2f}m/s keys={keypoints} "
                f"vo={self._last_vslam_status.get('vo_state', '?')} gate={gate}"
            )

        self.jsonl.write(json.dumps(sample, sort_keys=True) + "\n")
        self.jsonl.flush()
        self._last_map_pose = dict(map_pose) if map_pose is not None else None
        self._last_sample_time = now

    def _anomalies(self, map_pose: dict[str, float] | None, map_speed: float, yaw_rate: float) -> list[str]:
        anomalies: list[str] = []
        if map_pose is None:
            anomalies.append("missing map->base_link TF")
        if self._last_vslam_status and int(self._last_vslam_status.get("vo_state", 0)) != 1:
            anomalies.append(f"VSLAM vo_state={self._last_vslam_status.get('vo_state')}")
        if self._last_gate_health and not bool(self._last_gate_health.get("ready", True)):
            anomalies.append(f"VSLAM gate not ready: {self._last_gate_health.get('reason', 'unknown')}")
        if map_speed > 1.2:
            anomalies.append(f"pose jump/speed high: {map_speed:.2f} m/s")
        if yaw_rate > 2.2:
            anomalies.append(f"yaw jump/rate high: {math.degrees(yaw_rate):.1f} deg/s")
        for side, metrics in (("left", self._last_left_metrics), ("right", self._last_right_metrics)):
            if not metrics:
                continue
            if float(metrics.get("mean", 0.0)) < 30.0:
                anomalies.append(f"{side} image too dark mean={metrics.get('mean')}")
            if float(metrics.get("mean", 0.0)) > 230.0:
                anomalies.append(f"{side} image overexposed mean={metrics.get('mean')}")
            if float(metrics.get("lap_var", 9999.0)) < 25.0:
                anomalies.append(f"{side} image blurry/low texture lap_var={metrics.get('lap_var')}")
            if int(metrics.get("orb_keypoints", 9999)) < 80:
                anomalies.append(f"{side} low feature count keys={metrics.get('orb_keypoints')}")
        return anomalies

    def _save_snapshots(self, now: float, anomalies: list[str]) -> dict[str, str]:
        if now - self._last_snapshot_s < 1.0:
            return {}
        self._last_snapshot_s = now
        tag = datetime.fromtimestamp(now).strftime("%Y%m%d_%H%M%S_%f")[:-3]
        saved: dict[str, str] = {}
        for side, image in (("left", self._last_left), ("right", self._last_right)):
            if image is None:
                continue
            path = self.frame_dir / f"{tag}_{side}.png"
            cv2.imwrite(str(path), image)
            saved[side] = str(path)
        (self.frame_dir / f"{tag}_reason.txt").write_text("\n".join(anomalies) + "\n", encoding="utf-8")
        return saved

    def destroy_node(self) -> bool:
        self.jsonl.close()
        return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser()
    default_dir = Path("data/runs") / f"delocalization_monitor_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    parser.add_argument("--out-dir", type=Path, default=default_dir)
    parser.add_argument("--sample-hz", type=float, default=1.0)
    parser.add_argument("--image-period-s", type=float, default=1.0)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = DelocalizationMonitor(args.out_dir, args.sample_hz, args.image_period_s)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
