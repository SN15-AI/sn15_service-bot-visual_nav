from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from time import time
from typing import Any

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import String


@dataclass(frozen=True)
class ImageSummary:
    width: int
    height: int
    encoding: str
    step: int
    mean_luma: float
    saved_path: str


class RunRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_run_recorder")
        self.declare_parameter("output_dir", "data/runs/ros_blackbox")
        self.declare_parameter("image_topic", "/oak/rgb/image_raw")
        self.declare_parameter("image_period_s", 2.0)
        self.declare_parameter("max_image_count", 30)
        self.declare_parameter("record_images", True)
        self.declare_parameter("scan_topic", "/oak/rgbd/scan")
        self.declare_parameter("scan_period_s", 0.25)
        self.declare_parameter("imu_topic", "/oak/imu/data")
        self.declare_parameter("imu_period_s", 0.25)
        self.declare_parameter("odom_topic", "/sn15_vslam_gate/odometry")
        self.declare_parameter("manual_cmd_vel_topic", "/sn15/manual_cmd_vel")
        self.declare_parameter("depth_obstacle_state_topic", "/sn15_depth_scan_projector/state")
        self._output_dir = Path(str(self.get_parameter("output_dir").value)).expanduser()
        if not self._output_dir.is_absolute():
            self._output_dir = Path.cwd() / self._output_dir
        self._output_dir.mkdir(parents=True, exist_ok=True)
        self._image_dir = self._output_dir / "camera"
        self._image_dir.mkdir(parents=True, exist_ok=True)
        self._events_path = self._output_dir / "events.jsonl"
        self._image_period_s = float(self.get_parameter("image_period_s").value)
        self._max_image_count = int(self.get_parameter("max_image_count").value)
        self._record_images = bool(self.get_parameter("record_images").value)
        self._scan_period_s = float(self.get_parameter("scan_period_s").value)
        self._imu_period_s = float(self.get_parameter("imu_period_s").value)
        self._last_image_s = 0.0
        self._last_scan_s = 0.0
        self._last_imu_s = 0.0
        self._image_count = 0

        self.create_subscription(Twist, "/cmd_vel", lambda msg: self._record_twist("cmd_vel", msg), 20)
        self.create_subscription(Twist, "/cmd_vel_nav", lambda msg: self._record_twist("cmd_vel_nav", msg), 20)
        self.create_subscription(Twist, "/sn15/coverage_cmd_vel", lambda msg: self._record_twist("coverage_cmd_vel", msg), 20)
        self.create_subscription(
            Twist,
            str(self.get_parameter("manual_cmd_vel_topic").value),
            lambda msg: self._record_twist("manual_cmd_vel", msg),
            20,
        )
        self.create_subscription(Twist, "/sn15/safe_cmd_vel", lambda msg: self._record_twist("safe_cmd_vel", msg), 20)
        self.create_subscription(String, "/sn15_drive_bridge/state", lambda msg: self._record_string("drive_bridge_state", msg), 20)
        self.create_subscription(String, "/sn15_safety_gate/state", lambda msg: self._record_string("safety_gate_state", msg), 20)
        self.create_subscription(String, "/sn15/collision_monitor/state", lambda msg: self._record_string("collision_monitor_state", msg), 20)
        self.create_subscription(
            String,
            str(self.get_parameter("depth_obstacle_state_topic").value),
            lambda msg: self._record_string("depth_obstacle_state", msg),
            20,
        )
        self.create_subscription(String, "/sn15_round_trip_mission/state", lambda msg: self._record_string("mission_state", msg), 20)
        self.create_subscription(String, "/sn15_coverage_sweep/state", lambda msg: self._record_string("coverage_sweep_state", msg), 20)
        self.create_subscription(String, "/sn15_exploration_mission/state", lambda msg: self._record_string("exploration_mission_state", msg), 20)
        self.create_subscription(Twist, "/sn15/collision_cmd_vel", lambda msg: self._record_twist("collision_cmd_vel", msg), 20)
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._record_odom, 20)
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self._record_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._record_image,
            qos_profile_sensor_data,
        )
        self.create_subscription(Imu, str(self.get_parameter("imu_topic").value), self._record_imu, qos_profile_sensor_data)
        self._record("recorder_started", {"output_dir": str(self._output_dir)})
        self.get_logger().info(f"SN15 run recorder writing to {self._output_dir}")

    def _record_twist(self, event: str, msg: Twist) -> None:
        self._record(
            event,
            {
                "linear": {"x": msg.linear.x, "y": msg.linear.y, "z": msg.linear.z},
                "angular": {"x": msg.angular.x, "y": msg.angular.y, "z": msg.angular.z},
            },
        )

    def _record_string(self, event: str, msg: String) -> None:
        try:
            payload: Any = json.loads(msg.data)
        except json.JSONDecodeError:
            payload = msg.data
        self._record(event, payload)

    def _record_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        twist = msg.twist.twist
        self._record(
            "vslam_odometry",
            {
                "frame_id": msg.header.frame_id,
                "child_frame_id": msg.child_frame_id,
                "position": {"x": pose.position.x, "y": pose.position.y, "z": pose.position.z},
                "orientation": {
                    "x": pose.orientation.x,
                    "y": pose.orientation.y,
                    "z": pose.orientation.z,
                    "w": pose.orientation.w,
                },
                "linear": {"x": twist.linear.x, "y": twist.linear.y, "z": twist.linear.z},
                "angular": {"x": twist.angular.x, "y": twist.angular.y, "z": twist.angular.z},
            },
        )

    def _record_scan(self, msg: LaserScan) -> None:
        now_s = time()
        if now_s - self._last_scan_s < self._scan_period_s:
            return
        self._last_scan_s = now_s
        self._record(
            "obstacle_scan",
            {
                "frame_id": msg.header.frame_id,
                "stamp": {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec},
                "angle_min": msg.angle_min,
                "angle_max": msg.angle_max,
                "angle_increment": msg.angle_increment,
                "range_min": msg.range_min,
                "range_max": msg.range_max,
                "ranges": [float(value) for value in msg.ranges],
            },
        )

    def _record_imu(self, msg: Imu) -> None:
        now_s = time()
        if now_s - self._last_imu_s < self._imu_period_s:
            return
        self._last_imu_s = now_s
        self._record(
            "imu",
            {
                "frame_id": msg.header.frame_id,
                "stamp": {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec},
                "orientation": {
                    "x": msg.orientation.x,
                    "y": msg.orientation.y,
                    "z": msg.orientation.z,
                    "w": msg.orientation.w,
                },
                "angular_velocity": {
                    "x": msg.angular_velocity.x,
                    "y": msg.angular_velocity.y,
                    "z": msg.angular_velocity.z,
                },
                "linear_acceleration": {
                    "x": msg.linear_acceleration.x,
                    "y": msg.linear_acceleration.y,
                    "z": msg.linear_acceleration.z,
                },
            },
        )

    def _record_image(self, msg: Image) -> None:
        if not self._record_images or self._image_count >= self._max_image_count:
            return
        now_s = time()
        if now_s - self._last_image_s < self._image_period_s:
            return
        self._last_image_s = now_s
        self._image_count += 1
        summary = _save_image_snapshot(msg, self._image_dir / f"oak_rgb_{self._image_count:04d}")
        self._record("camera_snapshot", asdict(summary))

    def _record(self, event: str, payload: object) -> None:
        row = {
            "wall_time_s": time(),
            "ros_time": self.get_clock().now().nanoseconds,
            "event": event,
            "payload": payload,
        }
        with self._events_path.open("a", encoding="utf-8") as file:
            file.write(json.dumps(row, sort_keys=True) + "\n")


def _save_image_snapshot(msg: Image, path_stem: Path) -> ImageSummary:
    encoding = msg.encoding.lower()
    channels = _channel_count(encoding)
    row_stride = msg.step
    data = memoryview(msg.data)
    if channels == 1:
        pixels = _extract_mono_rows(data, msg.width, msg.height, row_stride)
        saved = path_stem.with_suffix(".pgm")
        _write_pgm(saved, msg.width, msg.height, pixels)
        mean_luma = sum(pixels) / max(len(pixels), 1)
    else:
        rgb = _extract_rgb_rows(data, msg.width, msg.height, row_stride, encoding)
        saved = path_stem.with_suffix(".ppm")
        _write_ppm(saved, msg.width, msg.height, rgb)
        mean_luma = _mean_rgb_luma(rgb)
    return ImageSummary(
        width=int(msg.width),
        height=int(msg.height),
        encoding=msg.encoding,
        step=int(msg.step),
        mean_luma=float(mean_luma),
        saved_path=str(saved),
    )


def _channel_count(encoding: str) -> int:
    if encoding in ("mono8", "8uc1"):
        return 1
    if encoding in ("rgb8", "bgr8", "8uc3"):
        return 3
    raise ValueError(f"unsupported image encoding for snapshot: {encoding}")


def _extract_mono_rows(data: memoryview, width: int, height: int, step: int) -> bytes:
    rows = bytearray()
    for row in range(height):
        start = row * step
        rows.extend(data[start : start + width])
    return bytes(rows)


def _extract_rgb_rows(data: memoryview, width: int, height: int, step: int, encoding: str) -> bytes:
    rows = bytearray()
    row_bytes = width * 3
    for row in range(height):
        start = row * step
        raw = bytes(data[start : start + row_bytes])
        if encoding == "bgr8":
            rows.extend(_bgr_to_rgb(raw))
        else:
            rows.extend(raw)
    return bytes(rows)


def _bgr_to_rgb(raw: bytes) -> bytes:
    rgb = bytearray(len(raw))
    for index in range(0, len(raw), 3):
        rgb[index] = raw[index + 2]
        rgb[index + 1] = raw[index + 1]
        rgb[index + 2] = raw[index]
    return bytes(rgb)


def _mean_rgb_luma(rgb: bytes) -> float:
    if not rgb:
        return 0.0
    total = 0.0
    for index in range(0, len(rgb), 3):
        total += 0.2126 * rgb[index] + 0.7152 * rgb[index + 1] + 0.0722 * rgb[index + 2]
    return total / (len(rgb) / 3)


def _write_pgm(path: Path, width: int, height: int, pixels: bytes) -> None:
    with path.open("wb") as file:
        file.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        file.write(pixels)


def _write_ppm(path: Path, width: int, height: int, pixels: bytes) -> None:
    with path.open("wb") as file:
        file.write(f"P6\n{width} {height}\n255\n".encode("ascii"))
        file.write(pixels)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RunRecorderNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
