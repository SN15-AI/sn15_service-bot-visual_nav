from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import numpy as np
from PIL import Image

DEFAULT_ROS_DISTRO = "jazzy"


@dataclass(frozen=True)
class StereoCalibration:
    width: int
    height: int
    left_k: tuple[float, float, float, float, float, float, float, float, float]
    right_k: tuple[float, float, float, float, float, float, float, float, float]
    left_d: tuple[float, ...]
    right_d: tuple[float, ...]
    distortion_model: str
    baseline_m: float
    left_frame: str = "front_stereo_camera_left_optical"
    right_frame: str = "front_stereo_camera_right_optical"
    imu_frame: str = "camera_gyro_optical_frame"
    base_frame: str = "base_link"


@dataclass(frozen=True)
class ReplayFrame:
    timestamp_ns: int
    left: Path
    right: Path


@dataclass(frozen=True)
class ImuSample:
    timestamp_ns: int
    accel: tuple[float, float, float]
    gyro: tuple[float, float, float]


@dataclass(frozen=True)
class IsaacRunnerReport:
    dataset_dir: str
    output_dir: str
    frames_published: int
    imu_samples_published: int
    odometry_samples: int
    command: list[str]
    dry_run: bool
    exit_reason: str


def load_manifest_frames(dataset_dir: Path, max_frames: int | None = None) -> list[ReplayFrame]:
    manifest = json.loads((dataset_dir / "manifest.json").read_text(encoding="utf-8"))
    frames: list[ReplayFrame] = []
    for item in manifest.get("associations", []):
        frames.append(
            ReplayFrame(
                timestamp_ns=int(item["timestamp_ns"]),
                left=dataset_dir / str(item["left"]),
                right=dataset_dir / str(item["right"]),
            )
        )
        if max_frames is not None and len(frames) >= max_frames:
            break
    return frames


def load_imu_samples(dataset_dir: Path) -> list[ImuSample]:
    path = dataset_dir / "imu.csv"
    if not path.exists():
        return []
    samples: list[ImuSample] = []
    with path.open(newline="", encoding="utf-8") as csv_file:
        for row in csv.DictReader(csv_file):
            samples.append(
                ImuSample(
                    timestamp_ns=int(row["timestamp_ns"]),
                    accel=(
                        float(row["accel_x_mps2"]),
                        float(row["accel_y_mps2"]),
                        float(row["accel_z_mps2"]),
                    ),
                    gyro=(
                        float(row["gyro_x_radps"]),
                        float(row["gyro_y_radps"]),
                        float(row["gyro_z_radps"]),
                    ),
                )
            )
    return samples


def load_stereo_calibration(dataset_dir: Path, frames: list[ReplayFrame]) -> StereoCalibration:
    image_width, image_height = _image_size(frames[0].left) if frames else (1280, 800)
    default_k = (570.0, 0.0, image_width / 2.0, 0.0, 570.0, image_height / 2.0, 0.0, 0.0, 1.0)
    calibration_path = dataset_dir / "calibration.json"
    if not calibration_path.exists():
        return StereoCalibration(image_width, image_height, default_k, default_k, (), (), "plumb_bob", 0.075)

    raw = json.loads(calibration_path.read_text(encoding="utf-8"))
    camera_data = {int(socket): data for socket, data in raw.get("cameraData", [])}
    rectification = raw.get("stereoRectificationData", {})
    left_socket = int(rectification.get("leftCameraSocket", 1))
    right_socket = int(rectification.get("rightCameraSocket", 2))
    left = camera_data.get(left_socket) or next(iter(camera_data.values()), {})
    right = camera_data.get(right_socket) or left
    left_k = _scaled_matrix3(left.get("intrinsicMatrix"), default_k, int(left.get("width") or image_width), int(left.get("height") or image_height), image_width, image_height)
    right_k = _scaled_matrix3(
        right.get("intrinsicMatrix"),
        left_k,
        int(right.get("width") or image_width),
        int(right.get("height") or image_height),
        image_width,
        image_height,
    )
    left_d = _distortion(left.get("distortionCoeff"))
    right_d = _distortion(right.get("distortionCoeff"))
    baseline_m = _baseline_m(left, right)
    model = "rational_polynomial" if len(left_d) >= 8 or len(right_d) >= 8 else "plumb_bob"
    return StereoCalibration(image_width, image_height, left_k, right_k, left_d, right_d, model, baseline_m)


def build_isaac_command() -> list[str]:
    return [
        "ros2",
        "run",
        "isaac_ros_visual_slam",
        "isaac_ros_visual_slam",
        "--ros-args",
        "-p",
        "enable_imu_fusion:=true",
        "-p",
        "rectified_images:=false",
        "-p",
        "image_jitter_threshold_ms:=5000.0",
        "-p",
        "sync_matching_threshold_ms:=50.0",
        "-p",
        "num_cameras:=2",
        "-p",
        "enable_slam_visualization:=false",
        "-p",
        "enable_landmarks_view:=false",
        "-p",
        "enable_observations_view:=false",
        "-p",
        "base_frame:=base_link",
        "-p",
        "imu_frame:=camera_gyro_optical_frame",
        "-p",
        "camera_optical_frames:=[front_stereo_camera_left_optical,front_stereo_camera_right_optical]",
        "-r",
        "visual_slam/image_0:=left/image_rect_mono",
        "-r",
        "visual_slam/camera_info_0:=left/camera_info_rect",
        "-r",
        "visual_slam/image_1:=right/image_rect_mono",
        "-r",
        "visual_slam/camera_info_1:=right/camera_info_rect",
        "-r",
        "visual_slam/imu:=camera/imu",
    ]


def run_replay(
    dataset_dir: Path,
    output_dir: Path,
    *,
    max_frames: int | None = None,
    dry_run: bool = False,
    startup_delay_s: float = 4.0,
    replay_rate_scale: float = 1.0,
    settle_time_s: float = 3.0,
) -> IsaacRunnerReport:
    frames = load_manifest_frames(dataset_dir, max_frames=max_frames)
    imu_samples = load_imu_samples(dataset_dir)
    calibration = load_stereo_calibration(dataset_dir, frames)
    output_dir.mkdir(parents=True, exist_ok=True)
    command = build_isaac_command()
    if not frames:
        raise ValueError(f"{dataset_dir} has no synchronized stereo frames")
    if not imu_samples:
        raise ValueError(f"{dataset_dir} has no IMU samples")
    if dry_run:
        report = IsaacRunnerReport(str(dataset_dir), str(output_dir), 0, 0, 0, command, True, "dry-run validation passed")
        _write_report(output_dir, report)
        return report

    poses: list[dict[str, object]] = []
    ros_log_dir = output_dir / "ros_logs"
    ros_log_dir.mkdir(parents=True, exist_ok=True)
    os.environ["ROS_LOG_DIR"] = str(ros_log_dir)
    isaac_log_path = output_dir / "isaac_ros_visual_slam.log"
    isaac_log = isaac_log_path.open("w", encoding="utf-8")
    process = subprocess.Popen(command, stdout=isaac_log, stderr=subprocess.STDOUT, text=True, env=_ros_env(ros_log_dir))
    try:
        _run_ros_publish_loop(
            dataset_dir,
            output_dir,
            frames,
            imu_samples,
            calibration,
            poses,
            startup_delay_s=startup_delay_s,
            replay_rate_scale=replay_rate_scale,
            settle_time_s=settle_time_s,
        )
    finally:
        _terminate_process(process)
        isaac_log.close()

    (output_dir / "vslam_trajectory.json").write_text(json.dumps({"poses": poses}, indent=2), encoding="utf-8")
    reason = "ok" if poses else "no odometry received from Isaac ROS Visual SLAM"
    report = IsaacRunnerReport(str(dataset_dir), str(output_dir), len(frames), len(imu_samples), len(poses), command, False, reason)
    _write_report(output_dir, report)
    if not poses:
        raise RuntimeError(reason)
    return report


def _run_ros_publish_loop(
    dataset_dir: Path,
    output_dir: Path,
    frames: list[ReplayFrame],
    imu_samples: list[ImuSample],
    calibration: StereoCalibration,
    poses: list[dict[str, object]],
    *,
    startup_delay_s: float,
    replay_rate_scale: float,
    settle_time_s: float,
) -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image as RosImage, Imu
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init(args=None)
    node = rclpy.create_node("sn15_isaac_dataset_replay")
    sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    left_pub = node.create_publisher(RosImage, "left/image_rect_mono", sensor_qos)
    right_pub = node.create_publisher(RosImage, "right/image_rect_mono", sensor_qos)
    left_info_pub = node.create_publisher(CameraInfo, "left/camera_info_rect", sensor_qos)
    right_info_pub = node.create_publisher(CameraInfo, "right/camera_info_rect", sensor_qos)
    imu_pub = node.create_publisher(Imu, "camera/imu", sensor_qos)

    def odom_callback(msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        poses.append(
            {
                "timestamp_s": _stamp_to_float(msg.header.stamp),
                "x_m": float(msg.pose.pose.position.x),
                "y_m": float(msg.pose.pose.position.y),
                "yaw_rad": _yaw_from_quaternion(q.x, q.y, q.z, q.w),
                "quality": "tracked",
                "source": "isaac_ros_vslam",
            }
        )

    node.create_subscription(Odometry, "/visual_slam/tracking/odometry", odom_callback, 50)
    static_broadcaster = StaticTransformBroadcaster(node)
    static_broadcaster.sendTransform(_static_transforms(calibration, TransformStamped))

    time.sleep(max(0.0, startup_delay_s))
    start_wall = time.monotonic()
    start_ns = frames[0].timestamp_ns
    imu_index = 0
    left_info = _camera_info(
        calibration.left_k,
        calibration.left_d,
        calibration.distortion_model,
        calibration.width,
        calibration.height,
        calibration.left_frame,
        calibration.baseline_m,
        False,
        CameraInfo,
    )
    right_info = _camera_info(
        calibration.right_k,
        calibration.right_d,
        calibration.distortion_model,
        calibration.width,
        calibration.height,
        calibration.right_frame,
        calibration.baseline_m,
        True,
        CameraInfo,
    )

    for frame in frames:
        target_delay = (frame.timestamp_ns - start_ns) / 1_000_000_000.0 / max(0.01, replay_rate_scale)
        while time.monotonic() - start_wall < target_delay:
            rclpy.spin_once(node, timeout_sec=0.005)
        while imu_index < len(imu_samples) and imu_samples[imu_index].timestamp_ns <= frame.timestamp_ns:
            imu_pub.publish(_imu_msg(imu_samples[imu_index], calibration.imu_frame, Imu))
            imu_index += 1
        stamp = _stamp(frame.timestamp_ns)
        left_info.header.stamp = stamp
        right_info.header.stamp = stamp
        left_info_pub.publish(left_info)
        right_info_pub.publish(right_info)
        left_pub.publish(_image_msg(frame.left, stamp, calibration.left_frame, RosImage))
        right_pub.publish(_image_msg(frame.right, stamp, calibration.right_frame, RosImage))
        rclpy.spin_once(node, timeout_sec=0.001)

    for sample in imu_samples[imu_index:]:
        imu_pub.publish(_imu_msg(sample, calibration.imu_frame, Imu))
    deadline = time.monotonic() + max(0.0, settle_time_s)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


def _ros_env(ros_log_dir: Path | None = None) -> dict[str, str]:
    env = os.environ.copy()
    ros_distro = env.get("ROS_DISTRO") or env.get("SN15_ROS_DISTRO") or DEFAULT_ROS_DISTRO
    gxf = env.get("SN15_ISAAC_GXF_ROOT", f"/opt/ros/{ros_distro}/share/isaac_ros_gxf/gxf/lib")
    cuda_root = env.get("SN15_CUDA_ROOT", "/usr/local/cuda")
    vpi_root = env.get("SN15_VPI_ROOT", "/opt/nvidia/vpi4")
    required = [
        f"{gxf}/serialization",
        f"{gxf}/core",
        f"{gxf}/std",
        f"{gxf}/cuda",
        f"{gxf}/multimedia",
        f"{gxf}/npp",
        f"{gxf}/logger",
        f"{vpi_root}/lib/x86_64-linux-gnu",
        f"{cuda_root}/targets/x86_64-linux/lib",
        f"{cuda_root}/lib64",
    ]
    existing = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join(required + ([existing] if existing else []))
    if ros_log_dir is not None:
        env["ROS_LOG_DIR"] = str(ros_log_dir)
    return env


def _write_report(output_dir: Path, report: IsaacRunnerReport) -> None:
    (output_dir / "isaac_runner_report.json").write_text(json.dumps(asdict(report), indent=2, sort_keys=True), encoding="utf-8")


def _terminate_process(process: subprocess.Popen[str]) -> None:
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


def _image_size(path: Path) -> tuple[int, int]:
    with Image.open(path) as image:
        return image.size


def _image_msg(path: Path, stamp, frame_id: str, msg_type):
    array = np.asarray(Image.open(path).convert("L"), dtype=np.uint8)
    msg = msg_type()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(array.shape[0])
    msg.width = int(array.shape[1])
    msg.encoding = "mono8"
    msg.is_bigendian = 0
    msg.step = int(array.shape[1])
    msg.data = array.tobytes()
    return msg


def _camera_info(
    k,
    d: tuple[float, ...],
    distortion_model: str,
    width: int,
    height: int,
    frame_id: str,
    baseline_m: float,
    is_right: bool,
    msg_type,
):
    msg = msg_type()
    msg.header.frame_id = frame_id
    msg.width = int(width)
    msg.height = int(height)
    msg.distortion_model = distortion_model
    msg.d = list(d)
    msg.k = list(k)
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [k[0], 0.0, k[2], -k[0] * baseline_m if is_right else 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def _imu_msg(sample: ImuSample, frame_id: str, msg_type):
    msg = msg_type()
    msg.header.stamp = _stamp(sample.timestamp_ns)
    msg.header.frame_id = frame_id
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = sample.accel
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = sample.gyro
    msg.orientation_covariance[0] = -1.0
    return msg


def _static_transforms(calibration: StereoCalibration, transform_type):
    left = transform_type()
    left.header.stamp = _stamp(0)
    left.header.frame_id = calibration.base_frame
    left.child_frame_id = calibration.left_frame
    left.transform.rotation.w = 1.0
    right = transform_type()
    right.header.stamp = _stamp(0)
    right.header.frame_id = calibration.base_frame
    right.child_frame_id = calibration.right_frame
    right.transform.translation.x = calibration.baseline_m
    right.transform.rotation.w = 1.0
    imu = transform_type()
    imu.header.stamp = _stamp(0)
    imu.header.frame_id = calibration.base_frame
    imu.child_frame_id = calibration.imu_frame
    imu.transform.rotation.w = 1.0
    return [left, right, imu]


def _stamp(timestamp_ns: int):
    from builtin_interfaces.msg import Time

    msg = Time()
    msg.sec = int(timestamp_ns // 1_000_000_000)
    msg.nanosec = int(timestamp_ns % 1_000_000_000)
    return msg


def _stamp_to_float(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _matrix3(value: object, default: tuple[float, ...]) -> tuple[float, float, float, float, float, float, float, float, float]:
    if not isinstance(value, list) or len(value) != 3:
        return tuple(float(v) for v in default)  # type: ignore[return-value]
    return tuple(float(value[row][col]) for row in range(3) for col in range(3))  # type: ignore[return-value]


def _scaled_matrix3(
    value: object,
    default: tuple[float, ...],
    source_width: int,
    source_height: int,
    target_width: int,
    target_height: int,
) -> tuple[float, float, float, float, float, float, float, float, float]:
    k = list(_matrix3(value, default))
    sx = target_width / max(1.0, float(source_width))
    sy = target_height / max(1.0, float(source_height))
    k[0] *= sx
    k[2] *= sx
    k[4] *= sy
    k[5] *= sy
    return tuple(k)  # type: ignore[return-value]


def _distortion(value: object) -> tuple[float, ...]:
    if not isinstance(value, list):
        return ()
    return tuple(float(item) for item in value[:8])


def _baseline_m(left: dict[str, object], right: dict[str, object]) -> float:
    candidates = [left, right]
    for camera in candidates:
        extrinsics = camera.get("extrinsics") if isinstance(camera, dict) else None
        if not isinstance(extrinsics, dict):
            continue
        for key in ("translation", "specTranslation"):
            translation = extrinsics.get(key)
            if isinstance(translation, dict) and "x" in translation:
                baseline_cm = abs(float(translation["x"]))
                if baseline_cm > 0.1:
                    return baseline_cm / 100.0
    return 0.075


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay an exported SN15 stereo+IMU dataset through Isaac ROS Visual SLAM.")
    parser.add_argument("--dataset", type=Path, default=Path(os.environ.get("SN15_VSLAM_DATASET", "")))
    parser.add_argument("--output", type=Path, default=Path(os.environ.get("SN15_VSLAM_OUTPUT", "")))
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--startup-delay-s", type=float, default=4.0)
    parser.add_argument("--replay-rate-scale", type=float, default=1.0)
    parser.add_argument("--settle-time-s", type=float, default=3.0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    if not str(args.dataset):
        parser.error("--dataset or SN15_VSLAM_DATASET is required")
    if not str(args.output):
        parser.error("--output or SN15_VSLAM_OUTPUT is required")
    try:
        report = run_replay(
            args.dataset,
            args.output,
            max_frames=args.max_frames,
            dry_run=args.dry_run,
            startup_delay_s=args.startup_delay_s,
            replay_rate_scale=args.replay_rate_scale,
            settle_time_s=args.settle_time_s,
        )
    except Exception as exc:
        print(f"Isaac VSLAM replay failed: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0 if report.odometry_samples > 0 or report.dry_run else 2


if __name__ == "__main__":
    raise SystemExit(main())
