from __future__ import annotations

import argparse
import asyncio
import base64
import io
import json
import logging
import math
import os
import queue
import signal
import subprocess
import threading
from collections import deque
from contextlib import asynccontextmanager
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from time import monotonic, sleep, time
from typing import Any, Callable

import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from PIL import Image, ImageDraw
from starlette.concurrency import run_in_threadpool

from sn15_camera.recorder import DatasetRecorder
from sn15_camera.depthai_source import DepthAICameraSource
from sn15_camera.streams import CameraFrame, CameraSource, FeatureTrackSample, ImuSample, SyntheticCameraSource
from sn15_drive.canalyst_transport import CanalystTransport, CanalystTransportConfig
from sn15_drive.four_inch_canalyst import (
    FourInchDriveConfig,
    RpmCommand,
    encode_dual_velocity_frame,
    send_motor_disable,
    send_motor_enable_sequence,
    send_repeated_frame,
    twist_to_rpm,
)
from sn15_mapping.calibration import CameraIntrinsics, intrinsics_from_calibration_json
from sn15_mapping.depth_projector import DepthProjectionConfig, DepthProjectionResult, DepthToGridProjector
from sn15_mapping.map_annotations import (
    MapContractError,
    MapPoint,
    annotations_from_payload,
    annotations_to_payload,
    build_path_preview,
    load_annotations,
    load_canonical_grid,
    load_ros_static_map_metadata,
    path_to_payload,
    pixel_to_world,
    save_annotations,
    suggest_path_preview,
)
from sn15_navigation.controller import VelocityCommand
from sn15_navigation.occupancy_grid import FREE, OCCUPIED, UNKNOWN, GridCell, OccupancyGrid

LOGGER = logging.getLogger(__name__)
STATIC_DIR = Path(__file__).with_name("static")


@dataclass(frozen=True)
class WebTeleopConfig:
    host: str = "127.0.0.1"
    port: int = 8080
    source: str = "depthai"
    fps: float = 12.0
    usb_speed: str = "high"
    stream_hz: float = 8.0
    map_hz: float = 2.0
    max_linear_mps: float = 0.8
    max_angular_radps: float = 1.0
    watchdog_timeout_s: float = 0.35
    real_drive: bool = False
    arm_token: str = ""
    drive_confirm: str = ""
    survey_root: str = "data/runs/web_surveys"
    run_root: str = "data/runs"
    canonical_map_dir: str = "maps/map_56.yaml"
    autonomous_navigation: bool = False
    navigation_confirm: str = ""
    ros_pose_bridge: bool = True
    ros_map_frame: str = "map"
    ros_base_frame: str = "base_link"
    ros_vslam_odometry_topic: str = "/visual_slam/tracking/odometry"
    live_isaac_vslam: bool = False
    vslam_mono_resolution: str = "400p"


@dataclass(frozen=True)
class RecoveryResult:
    recovered: bool
    message: str
    option: str | None = None
    attempts: int = 0

    def __bool__(self) -> bool:
        return self.recovered


@dataclass(frozen=True)
class EncodedView:
    media_type: str
    payload_b64: str
    timestamp_s: float
    sequence: int
    width: int
    height: int

    def data_url(self) -> str:
        return f"data:{self.media_type};base64,{self.payload_b64}"


@dataclass(frozen=True)
class StaticManeuverConfig:
    robot_width_m: float = 0.45
    robot_length_m: float = 0.60
    camera_offset_right_m: float = 0.01
    camera_to_front_m: float = 0.04
    safety_margin_m: float = 0.12
    forward_lookahead_m: float = 1.0
    maneuver_clearance_m: float = 0.65


@dataclass(frozen=True)
class VslamReadinessConfig:
    min_stereo_rate_hz: float = 4.0
    min_pose_rate_hz: float = 2.0
    max_pose_age_s: float = 1.0
    max_stereo_age_s: float = 1.5
    hard_max_stereo_age_s: float = 3.0
    max_pose_jump_m: float = 0.75
    max_yaw_jump_rad: float = 1.2
    max_recent_tracking_errors: int = 12


class LiveIsaacVslamPublisher:
    def __init__(self, *, enabled: bool, ros_log_dir: Path = Path("data/runs/ros_logs")) -> None:
        self.enabled = enabled
        self.ros_log_dir = ros_log_dir
        self._lock = threading.Lock()
        self._started = False
        self._error: str | None = None
        self._node: Any | None = None
        self._rclpy: Any | None = None
        self._publishers: dict[str, Any] = {}
        self._message_types: dict[str, Any] = {}
        self._static_broadcaster: Any | None = None
        self._calibration: Any | None = None
        self._isaac_process: subprocess.Popen[str] | None = None
        self._published_counts: dict[str, int] = {}
        self._stereo_buffer: dict[int, dict[str, CameraFrame]] = {}
        self._last_ros_stamp_ns = 0
        self._last_stereo_publish_s: float | None = None
        self._stereo_publish_times: deque[float] = deque(maxlen=60)
        self._max_recent_stereo_interval_s = 0.0
        self._latest_image_sizes: dict[str, tuple[int, int]] = {}
        self._latest_camera_info_sizes: dict[str, tuple[int, int]] = {}
        self._last_log_scan_s = 0.0
        self._log_diagnostics: dict[str, Any] = {
            "dimension_mismatch_errors": 0,
            "tracking_lost_warnings": 0,
            "failed_track_errors": 0,
            "pnp_failures": 0,
            "latest_issue": None,
        }

    def observe(self, item: CameraFrame | ImuSample | FeatureTrackSample, *, calibration_json: str | None) -> None:
        if not self.enabled:
            return
        if isinstance(item, FeatureTrackSample):
            return
        with self._lock:
            try:
                if not self._started:
                    self._start_locked()
                if self._node is None:
                    return
                if isinstance(item, CameraFrame):
                    if item.stream not in ("left", "right"):
                        return
                    self._ensure_calibration_locked(item, calibration_json)
                    self._buffer_stereo_frame_locked(item)
                elif isinstance(item, ImuSample):
                    self._publish_imu_locked(item)
            except Exception as exc:  # pragma: no cover - hardware/ROS integration guard
                LOGGER.exception("live Isaac VSLAM publisher failed")
                self._error = str(exc)

    def close(self) -> None:
        with self._lock:
            self._terminate_isaac_locked()
            if self._node is not None:
                self._node.destroy_node()
            self._started = False

    def _terminate_isaac_locked(self) -> None:
        if self._isaac_process is None or self._isaac_process.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(self._isaac_process.pid), signal.SIGTERM)
        except ProcessLookupError:
            return
        except OSError:
            self._isaac_process.terminate()
        try:
            self._isaac_process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(self._isaac_process.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            except OSError:
                self._isaac_process.kill()
            self._isaac_process.wait(timeout=3)

    def status(self) -> dict[str, Any]:
        with self._lock:
            now_s = monotonic()
            stereo_age_s = None if self._last_stereo_publish_s is None else now_s - self._last_stereo_publish_s
            stereo_rate_hz = 0.0
            if len(self._stereo_publish_times) >= 2:
                elapsed_s = self._stereo_publish_times[-1] - self._stereo_publish_times[0]
                if elapsed_s > 0.0:
                    stereo_rate_hz = (len(self._stereo_publish_times) - 1) / elapsed_s
            return {
                "enabled": self.enabled,
                "started": self._started,
                "error": self._error,
                "isaac_running": self._isaac_process is not None and self._isaac_process.poll() is None,
                "published_counts": dict(self._published_counts),
                "stereo_age_s": None if stereo_age_s is None else round(stereo_age_s, 3),
                "stereo_rate_hz": round(stereo_rate_hz, 2),
                "max_recent_stereo_interval_s": round(self._max_recent_stereo_interval_s, 3),
                "calibration_size": None
                if self._calibration is None
                else {"width": int(self._calibration.width), "height": int(self._calibration.height)},
                "latest_image_sizes": {key: {"width": size[0], "height": size[1]} for key, size in self._latest_image_sizes.items()},
                "latest_camera_info_sizes": {
                    key: {"width": size[0], "height": size[1]} for key, size in self._latest_camera_info_sizes.items()
                },
                "log_diagnostics": self._scan_isaac_log_locked(),
            }

    def _scan_isaac_log_locked(self) -> dict[str, Any]:
        now_s = monotonic()
        if now_s - self._last_log_scan_s < 1.0:
            return dict(self._log_diagnostics)
        self._last_log_scan_s = now_s
        path = self.ros_log_dir / "live_isaac_ros_visual_slam.log"
        if not path.exists():
            return dict(self._log_diagnostics)
        try:
            with path.open("rb") as log_file:
                log_file.seek(0, os.SEEK_END)
                size = log_file.tell()
                log_file.seek(max(0, size - 128_000))
                text = log_file.read().decode("utf-8", errors="replace")
        except OSError as exc:
            self._log_diagnostics = {**self._log_diagnostics, "latest_issue": f"log read failed: {exc}"}
            return dict(self._log_diagnostics)
        issue_lines = [
            line.strip()
            for line in text.splitlines()
            if "Image 0 dimensions" in line
            or "Visual tracking is lost" in line
            or "Can't select enough new tracks" in line
            or "Failed to track on the PnP stage" in line
        ]
        self._log_diagnostics = {
            "dimension_mismatch_errors": text.count("do not correspond to camera resolution"),
            "tracking_lost_warnings": text.count("Visual tracking is lost"),
            "failed_track_errors": text.count("Can't select enough new tracks"),
            "pnp_failures": text.count("Failed to track on the PnP stage"),
            "latest_issue": issue_lines[-1] if issue_lines else None,
        }
        return dict(self._log_diagnostics)

    def _start_locked(self) -> None:
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image as RosImage, Imu
        from tf2_ros import StaticTransformBroadcaster

        from sn15_vslam.isaac_runner import _ros_env, build_isaac_command

        if not rclpy.ok():
            rclpy.init(args=None)
        self._rclpy = rclpy
        self._node = rclpy.create_node("sn15_live_oakd_vslam_publisher")
        self._message_types = {
            "camera_info": CameraInfo,
            "image": RosImage,
            "imu": Imu,
            "transform": TransformStamped,
        }
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self._publishers = {
            "left": self._node.create_publisher(RosImage, "left/image_rect_mono", sensor_qos),
            "right": self._node.create_publisher(RosImage, "right/image_rect_mono", sensor_qos),
            "left_info": self._node.create_publisher(CameraInfo, "left/camera_info_rect", sensor_qos),
            "right_info": self._node.create_publisher(CameraInfo, "right/camera_info_rect", sensor_qos),
            "imu": self._node.create_publisher(Imu, "camera/imu", sensor_qos),
        }
        self._static_broadcaster = StaticTransformBroadcaster(self._node)
        self.ros_log_dir.mkdir(parents=True, exist_ok=True)
        env = _ros_env(self.ros_log_dir)
        env["ROS_LOG_DIR"] = str(self.ros_log_dir.resolve())
        env["PYTHONPATH"] = os.environ.get("PYTHONPATH", "")
        command = build_isaac_command()
        log_path = self.ros_log_dir / "live_isaac_ros_visual_slam.log"
        log_file = log_path.open("a", encoding="utf-8")
        self._isaac_process = subprocess.Popen(command, stdout=log_file, stderr=subprocess.STDOUT, text=True, env=env, start_new_session=True)
        self._started = True
        self._error = None

    def _ensure_calibration_locked(self, frame: CameraFrame, calibration_json: str | None) -> None:
        width = int(frame.width)
        height = int(frame.height)
        if self._calibration is not None and (self._calibration.width, self._calibration.height) == (width, height):
            return
        from sn15_vslam.isaac_runner import StereoCalibration, _baseline_m, _distortion, _scaled_matrix3, _static_transforms

        default_k = (570.0, 0.0, width / 2.0, 0.0, 570.0, height / 2.0, 0.0, 0.0, 1.0)
        left_k = default_k
        right_k = default_k
        left_d: tuple[float, ...] = ()
        right_d: tuple[float, ...] = ()
        baseline_m = 0.075
        distortion_model = "plumb_bob"
        if calibration_json:
            raw = json.loads(calibration_json)
            camera_data = {int(socket): data for socket, data in raw.get("cameraData", [])}
            rectification = raw.get("stereoRectificationData", {})
            left_socket = int(rectification.get("leftCameraSocket", 1))
            right_socket = int(rectification.get("rightCameraSocket", 2))
            left = camera_data.get(left_socket) or next(iter(camera_data.values()), {})
            right = camera_data.get(right_socket) or left
            left_k = _scaled_matrix3(left.get("intrinsicMatrix"), default_k, int(left.get("width") or width), int(left.get("height") or height), width, height)
            right_k = _scaled_matrix3(right.get("intrinsicMatrix"), left_k, int(right.get("width") or width), int(right.get("height") or height), width, height)
            left_d = _distortion(left.get("distortionCoeff"))
            right_d = _distortion(right.get("distortionCoeff"))
            baseline_m = _baseline_m(left, right)
            distortion_model = "rational_polynomial" if len(left_d) >= 8 or len(right_d) >= 8 else "plumb_bob"
        self._calibration = StereoCalibration(width, height, left_k, right_k, left_d, right_d, distortion_model, baseline_m)
        self._static_broadcaster.sendTransform(_static_transforms(self._calibration, self._message_types["transform"]))

    def _buffer_stereo_frame_locked(self, frame: CameraFrame) -> None:
        frames = self._stereo_buffer.setdefault(frame.sequence, {})
        frames[frame.stream] = frame
        if "left" not in frames or "right" not in frames:
            self._prune_stereo_buffer_locked()
            return
        left = frames["left"]
        right = frames["right"]
        stamp_ns = self._next_ros_stamp_ns_locked()
        self._publish_image_locked(left, stamp_ns)
        self._publish_image_locked(right, stamp_ns)
        now_s = monotonic()
        if self._last_stereo_publish_s is not None:
            self._max_recent_stereo_interval_s = max(self._max_recent_stereo_interval_s * 0.98, now_s - self._last_stereo_publish_s)
        self._last_stereo_publish_s = now_s
        self._stereo_publish_times.append(now_s)
        self._stereo_buffer.pop(frame.sequence, None)
        self._prune_stereo_buffer_locked()

    def _next_ros_stamp_ns_locked(self) -> int:
        stamp_ns = int(time() * 1_000_000_000)
        if stamp_ns <= self._last_ros_stamp_ns:
            stamp_ns = self._last_ros_stamp_ns + 1
        self._last_ros_stamp_ns = stamp_ns
        return stamp_ns

    def _prune_stereo_buffer_locked(self) -> None:
        if len(self._stereo_buffer) <= 12:
            return
        for sequence in sorted(self._stereo_buffer)[:-12]:
            self._stereo_buffer.pop(sequence, None)

    def _publish_image_locked(self, frame: CameraFrame, stamp_ns: int) -> None:
        from sn15_vslam.isaac_runner import _camera_info, _stamp

        msg = self._message_types["image"]()
        msg.header.stamp = _stamp(stamp_ns)
        msg.header.frame_id = self._calibration.left_frame if frame.stream == "left" else self._calibration.right_frame
        msg.height = int(frame.height)
        msg.width = int(frame.width)
        msg.encoding = "mono8"
        msg.is_bigendian = 0
        msg.step = int(frame.width)
        msg.data = frame.payload
        info_key = "left_info" if frame.stream == "left" else "right_info"
        image_key = frame.stream
        is_right = frame.stream == "right"
        info = _camera_info(
            self._calibration.right_k if is_right else self._calibration.left_k,
            self._calibration.right_d if is_right else self._calibration.left_d,
            self._calibration.distortion_model,
            frame.width,
            frame.height,
            self._calibration.right_frame if is_right else self._calibration.left_frame,
            self._calibration.baseline_m,
            is_right,
            self._message_types["camera_info"],
        )
        info.header.stamp = msg.header.stamp
        info.width = int(msg.width)
        info.height = int(msg.height)
        self._publishers[info_key].publish(info)
        self._publishers[image_key].publish(msg)
        self._published_counts[image_key] = self._published_counts.get(image_key, 0) + 1
        self._latest_image_sizes[image_key] = (int(msg.width), int(msg.height))
        self._latest_camera_info_sizes[info_key] = (int(info.width), int(info.height))

    def _publish_imu_locked(self, sample: ImuSample) -> None:
        if self._calibration is None:
            return
        from sn15_vslam.isaac_runner import _stamp

        msg = self._message_types["imu"]()
        stamp_ns = self._next_ros_stamp_ns_locked()
        msg.header.stamp = _stamp(stamp_ns)
        msg.header.frame_id = self._calibration.imu_frame
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = sample.accel_mps2
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = sample.gyro_radps
        msg.orientation_covariance[0] = -1.0
        self._publishers["imu"].publish(msg)
        self._published_counts["imu"] = self._published_counts.get("imu", 0) + 1


class LiveVisionState:
    def __init__(
        self,
        source: CameraSource,
        map_config: DepthProjectionConfig | None = None,
        survey_recorder: "TeleopSurveyRecorder | None" = None,
        vslam_publisher: "LiveIsaacVslamPublisher | None" = None,
    ) -> None:
        self.source = source
        self.map_config = map_config or DepthProjectionConfig(sample_stride=6)
        self.survey_recorder = survey_recorder
        self.vslam_publisher = vslam_publisher
        self._projector = DepthToGridProjector(self.map_config)
        self._static_projector = DepthToGridProjector(replace(self.map_config, inflation_radius_m=0.0))
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._latest_rgb: EncodedView | None = None
        self._latest_map: EncodedView | None = None
        self._latest_projection: DepthProjectionResult | None = None
        self._latest_grid: OccupancyGrid | None = None
        self._latest_imu: ImuSample | None = None
        self._status: dict[str, Any] = {"running": False, "error": None}
        self._calibration_json: str | None = None
        self._last_depth_projection_s = 0.0
        self._depth_projection_period_s = 0.5
        self._last_rgb_encode_s = 0.0
        self._rgb_encode_period_s = 1.0 / 8.0

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sn15-live-vision", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "status": dict(self._status),
                "rgb": self._latest_rgb,
                "map": self._latest_map,
                "projection": asdict(self._latest_projection) if self._latest_projection else None,
                "grid": self._latest_grid,
                "imu": asdict(self._latest_imu) if self._latest_imu else None,
            }

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._calibration_json = self.source.calibration_json()
                capabilities = self.source.capabilities()
                with self._lock:
                    self._status = {"running": True, "error": None, "capabilities": capabilities}
                for item in self.source.frames():
                    if self._stop.is_set():
                        break
                    if self.vslam_publisher is not None:
                        self.vslam_publisher.observe(item, calibration_json=self._calibration_json)
                    if self.survey_recorder is not None:
                        self.survey_recorder.observe(item)
                    if isinstance(item, ImuSample):
                        with self._lock:
                            self._latest_imu = item
                        continue
                    if item.stream == "rgb":
                        now_s = monotonic()
                        if now_s - self._last_rgb_encode_s < self._rgb_encode_period_s:
                            continue
                        self._last_rgb_encode_s = now_s
                        rgb = self._encode_rgb(item)
                        with self._lock:
                            self._latest_rgb = rgb
                    elif item.stream == "depth":
                        now_s = monotonic()
                        if now_s - self._last_depth_projection_s < self._depth_projection_period_s:
                            continue
                        self._last_depth_projection_s = now_s
                        map_view, projection, grid, static_grid = self._encode_map(item)
                        with self._lock:
                            self._latest_map = map_view
                            self._latest_projection = projection
                            self._latest_grid = static_grid
            except Exception as exc:  # pragma: no cover - exercised in hardware mode
                LOGGER.exception("vision stream failed; retrying")
                with self._lock:
                    self._status = {"running": False, "error": str(exc), "retrying": True}
                sleep(2.0)
            finally:
                with self._lock:
                    self._status = {**self._status, "running": False}

    def _encode_rgb(self, frame: CameraFrame) -> EncodedView:
        if frame.encoding != "rgb8":
            raise ValueError(f"unsupported RGB encoding: {frame.encoding}")
        array = np.frombuffer(frame.payload, dtype=np.uint8).reshape((frame.height, frame.width, 3))
        image = Image.fromarray(array, mode="RGB")
        return _encode_pil(image, "JPEG", "image/jpeg", frame.sequence)

    def _encode_map(self, frame: CameraFrame) -> tuple[EncodedView, DepthProjectionResult, OccupancyGrid, OccupancyGrid]:
        if frame.encoding != "depth_u16_le":
            raise ValueError(f"unsupported depth encoding: {frame.encoding}")
        depth = np.frombuffer(frame.payload, dtype="<u2").reshape((frame.height, frame.width))
        intrinsics = intrinsics_from_calibration_json(self._calibration_json, frame)
        grid, result = self._projector.project(depth, intrinsics)
        static_grid, _ = self._static_projector.project(depth, intrinsics)
        image = occupancy_grid_to_image(grid, result, size_px=520)
        return _encode_pil(image, "PNG", "image/png", frame.sequence), result, grid, static_grid


class TeleopSurveyRecorder:
    QUEUE_MAXSIZE = 160
    STOP_DRAIN_TIMEOUT_S = 4.0
    MAX_RECORDED_IMU_HZ = 50.0

    def __init__(self, survey_root: Path) -> None:
        self.survey_root = survey_root
        self._lock = threading.Lock()
        self._active_dir: Path | None = None
        self._last_output_dir: Path | None = None
        self._imu_file: Any | None = None
        self._feature_files: dict[str, Any] = {}
        self._commands_file: Any | None = None
        self._started_s = 0.0
        self._frame_counts: dict[str, int] = {}
        self._capabilities: dict[str, object] = {}
        self._last_error: str | None = None
        self._last_warning: str | None = None
        self._dropped_counts: dict[str, int] = {}
        self._queued_counts: dict[str, int] = {}
        self._accepting_writes = False
        self._last_recorded_imu_s = 0.0
        self._write_queue: queue.Queue[CameraFrame | ImuSample | FeatureTrackSample | dict[str, object]] = queue.Queue(
            maxsize=self.QUEUE_MAXSIZE
        )
        self._writer = threading.Thread(target=self._writer_loop, name="sn15-survey-writer", daemon=True)
        self._writer.start()

    def start(self, *, calibration_json: str | None, capabilities: dict[str, object]) -> dict[str, Any]:
        with self._lock:
            if self._active_dir is not None:
                return self.status_locked()
            self.survey_root.mkdir(parents=True, exist_ok=True)
            self._started_s = time()
            run_name = f"survey_{int(self._started_s)}"
            output_dir = self.survey_root / run_name
            suffix = 1
            while output_dir.exists():
                suffix += 1
                output_dir = self.survey_root / f"{run_name}_{suffix}"
            output_dir.mkdir(parents=True)
            if calibration_json is not None:
                (output_dir / "calibration.json").write_text(calibration_json, encoding="utf-8")
            self._imu_file = (output_dir / "imu.jsonl").open("w", encoding="utf-8")
            self._commands_file = (output_dir / "teleop_commands.jsonl").open("w", encoding="utf-8")
            self._frame_counts = {}
            self._dropped_counts = {}
            self._queued_counts = {}
            self._capabilities = capabilities
            self._last_error = None
            self._last_warning = None
            self._last_recorded_imu_s = 0.0
            self._active_dir = output_dir
            self._accepting_writes = True
            return self.status_locked()

    def stop(self) -> dict[str, Any]:
        with self._lock:
            if self._active_dir is None:
                return self.status_locked()
            self._accepting_writes = False
        self._drain_queue(timeout_s=self.STOP_DRAIN_TIMEOUT_S)
        with self._lock:
            if self._active_dir is None:
                return self.status_locked()
            completed_dir = self._active_dir
            self._write_manifest_locked()
            if self._imu_file is not None:
                self._imu_file.close()
            if self._commands_file is not None:
                self._commands_file.close()
            for feature_file in self._feature_files.values():
                feature_file.close()
            self._imu_file = None
            self._feature_files = {}
            self._commands_file = None
            self._active_dir = None
            self._last_output_dir = completed_dir
            return self.status_locked()

    def observe(self, item: CameraFrame | ImuSample | FeatureTrackSample) -> None:
        with self._lock:
            if self._active_dir is None or not self._accepting_writes:
                return
            if isinstance(item, ImuSample):
                now_s = monotonic()
                min_period_s = 1.0 / self.MAX_RECORDED_IMU_HZ
                if now_s - self._last_recorded_imu_s < min_period_s:
                    self._record_drop_locked("imu")
                    return
                self._last_recorded_imu_s = now_s
            stream = item.stream if isinstance(item, (CameraFrame, FeatureTrackSample)) else "imu"
            self._enqueue_write_locked(item, stream=stream)

    def observe_command(self, command: VelocityCommand, rpm: RpmCommand, *, source: str, real_drive: bool) -> None:
        with self._lock:
            if self._active_dir is None or self._commands_file is None or not self._accepting_writes:
                return
            entry = {
                "wall_time_s": time(),
                "source": source,
                "linear_mps": command.linear_mps,
                "angular_radps": command.angular_radps,
                "left_rpm": rpm.left_rpm,
                "right_rpm": rpm.right_rpm,
                "real_drive": real_drive,
            }
            self._enqueue_write_locked(entry, stream="commands")

    def _enqueue_write_locked(self, item: CameraFrame | ImuSample | FeatureTrackSample | dict[str, object], *, stream: str) -> None:
        try:
            self._write_queue.put_nowait(item)
        except queue.Full:
            self._record_drop_locked(stream)
            self._last_warning = f"survey recorder queue full; dropped {stream} sample to preserve live VSLAM rate"
            return
        self._frame_counts[stream] = self._frame_counts.get(stream, 0) + 1
        self._queued_counts[stream] = self._queued_counts.get(stream, 0) + 1

    def _record_drop_locked(self, stream: str) -> None:
        self._dropped_counts[stream] = self._dropped_counts.get(stream, 0) + 1

    def status(self) -> dict[str, Any]:
        with self._lock:
            return self.status_locked()

    def status_locked(self) -> dict[str, Any]:
        return {
            "active": self._active_dir is not None,
            "output_dir": str(self._active_dir) if self._active_dir is not None else None,
            "last_output_dir": str(self._last_output_dir) if self._last_output_dir is not None else None,
            "duration_s": round(time() - self._started_s, 2) if self._active_dir is not None else 0.0,
            "frame_counts": dict(self._frame_counts),
            "dropped_counts": dict(self._dropped_counts),
            "queued_counts": dict(self._queued_counts),
            "writer_queue_depth": self._write_queue.qsize(),
            "writer_queue_max": self.QUEUE_MAXSIZE,
            "last_error": self._last_error,
            "last_warning": self._last_warning,
        }

    def _drain_queue(self, *, timeout_s: float) -> None:
        deadline_s = monotonic() + timeout_s
        while self._write_queue.unfinished_tasks > 0 and monotonic() < deadline_s:
            sleep(0.01)
        if self._write_queue.unfinished_tasks > 0:
            with self._lock:
                self._last_warning = (
                    f"survey recorder stopped with {self._write_queue.unfinished_tasks} queued samples still pending"
                )

    def _writer_loop(self) -> None:
        while True:
            item = self._write_queue.get()
            try:
                self._write_item(item)
            except Exception as exc:  # pragma: no cover - disk failures are environment-dependent
                with self._lock:
                    self._last_error = str(exc)
            finally:
                self._write_queue.task_done()

    def _write_item(self, item: CameraFrame | ImuSample | FeatureTrackSample | dict[str, object]) -> None:
        with self._lock:
            active_dir = self._active_dir
            imu_file = self._imu_file
            commands_file = self._commands_file
            if active_dir is None:
                return
        if isinstance(item, CameraFrame):
            DatasetRecorder._write_frame(active_dir, item)
            return
        if isinstance(item, FeatureTrackSample):
            with self._lock:
                if self._active_dir is None:
                    return
                feature_file = self._feature_files.get(item.stream)
                if feature_file is None:
                    feature_file = (self._active_dir / f"{item.stream}.jsonl").open("w", encoding="utf-8")
                    self._feature_files[item.stream] = feature_file
                feature_file.write(json.dumps(asdict(item), sort_keys=True) + "\n")
            return
        if isinstance(item, ImuSample):
            if imu_file is not None:
                imu_file.write(json.dumps(asdict(item), sort_keys=True) + "\n")
            return
        if commands_file is not None:
            commands_file.write(json.dumps(item, sort_keys=True) + "\n")

    def _write_manifest_locked(self) -> None:
        if self._active_dir is None:
            return
        manifest = {
            "mode": "oakd_imu_teleop_survey",
            "lidar_used": False,
            "started_wall_time_s": self._started_s,
            "stopped_wall_time_s": time(),
            "duration_s": time() - self._started_s,
            "frame_counts": dict(self._frame_counts),
            "dropped_counts": dict(self._dropped_counts),
            "queued_counts": dict(self._queued_counts),
            "capabilities": self._capabilities,
            "metadata_files": {
                "calibration": "calibration.json",
                "imu": "imu.jsonl",
                "teleop_commands": "teleop_commands.jsonl",
                "features_left": "features_left.jsonl",
                "features_right": "features_right.jsonl",
            },
            "health": {
                "ok": self._last_error is None and self._frame_counts.get("rgb", 0) > 0,
                "last_error": self._last_error,
                "last_warning": self._last_warning,
            },
            "notes": [
                "Recorded from SN15 web teleop live stream.",
                "Inputs are OAK-D RGB, stereo depth, calibration, IMU, OAK hardware feature tracks, and teleop velocity commands.",
                "LiDAR is intentionally not used.",
            ],
        }
        (self._active_dir / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True), encoding="utf-8")


class LiveMapPose:
    LOCALIZED_SOURCES = {"isaac_ros_map_localization", "isaac_ros_visual_slam_map"}

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._available = False
        self._x_m = 0.0
        self._y_m = 0.0
        self._yaw_rad = 0.0
        self._linear_mps = 0.0
        self._angular_radps = 0.0
        now_s = monotonic()
        self._last_observation_s = now_s
        self._last_integration_s = now_s
        self._source = "uninitialized"
        self._last_observation_delta_m = 0.0
        self._last_observation_yaw_delta_rad = 0.0
        self._observations: deque[tuple[float, float, float, float, str]] = deque(maxlen=240)

    def set_pose(self, x_m: float, y_m: float, yaw_rad: float = 0.0, *, source: str = "manual_estimate") -> dict[str, Any]:
        with self._lock:
            now_s = monotonic()
            if self._available:
                self._last_observation_delta_m = math.hypot(float(x_m) - self._x_m, float(y_m) - self._y_m)
                self._last_observation_yaw_delta_rad = abs(_normalize_angle(float(yaw_rad) - self._yaw_rad))
            else:
                self._last_observation_delta_m = 0.0
                self._last_observation_yaw_delta_rad = 0.0
            self._available = True
            self._x_m = float(x_m)
            self._y_m = float(y_m)
            self._yaw_rad = float(yaw_rad)
            self._linear_mps = 0.0
            self._angular_radps = 0.0
            self._last_observation_s = now_s
            self._last_integration_s = now_s
            self._source = source
            self._observations.append((now_s, self._x_m, self._y_m, self._yaw_rad, self._source))
            return self.status_locked()

    def update_command(self, command: VelocityCommand, *, source: str = "teleop_dead_reckoning") -> None:
        with self._lock:
            self._integrate_locked(monotonic())
            self._linear_mps = command.linear_mps
            self._angular_radps = command.angular_radps
            is_motion_command = abs(command.linear_mps) > 1e-6 or abs(command.angular_radps) > 1e-6
            if self._available and is_motion_command and self._source not in self.LOCALIZED_SOURCES:
                self._source = source

    def status(self) -> dict[str, Any]:
        with self._lock:
            self._integrate_locked(monotonic())
            return self.status_locked()

    def status_locked(self) -> dict[str, Any]:
        age_s = monotonic() - self._last_observation_s
        note = (
            "online Isaac ROS map-frame pose"
            if self._source in self.LOCALIZED_SOURCES
            else "manual/dead-reckoned estimate until online Isaac ROS map localization is connected"
        )
        pose_rate_hz = 0.0
        if len(self._observations) >= 2:
            elapsed = self._observations[-1][0] - self._observations[0][0]
            if elapsed > 0.0:
                pose_rate_hz = (len(self._observations) - 1) / elapsed
        recent_window_s = 5.0
        recent_cutoff = monotonic() - recent_window_s
        recent = [item for item in self._observations if item[0] >= recent_cutoff]
        recent_motion_m = 0.0
        if len(recent) >= 2:
            recent_motion_m = math.hypot(recent[-1][1] - recent[0][1], recent[-1][2] - recent[0][2])
        return {
            "available": self._available,
            "source": self._source,
            "frame": "map",
            "x_m": self._x_m if self._available else None,
            "y_m": self._y_m if self._available else None,
            "yaw_rad": self._yaw_rad if self._available else None,
            "age_s": round(age_s, 3),
            "stale": age_s > 1.0,
            "last_observation_delta_m": round(self._last_observation_delta_m, 4),
            "last_observation_yaw_delta_rad": round(self._last_observation_yaw_delta_rad, 4),
            "observation_rate_hz": round(pose_rate_hz, 2),
            "recent_motion_m": round(recent_motion_m, 3),
            "recent_observations": len(recent),
            "note": note,
        }

    def _integrate_locked(self, now_s: float) -> None:
        dt = max(0.0, now_s - self._last_integration_s)
        self._last_integration_s = now_s
        if not self._available or dt <= 0.0:
            return
        if self._source in self.LOCALIZED_SOURCES:
            return
        self._last_observation_s = now_s
        if abs(self._angular_radps) < 1e-6:
            self._x_m += self._linear_mps * dt * math.cos(self._yaw_rad)
            self._y_m += self._linear_mps * dt * math.sin(self._yaw_rad)
            return
        new_yaw = self._yaw_rad + self._angular_radps * dt
        radius = self._linear_mps / self._angular_radps if abs(self._angular_radps) > 1e-9 else 0.0
        self._x_m += radius * (math.sin(new_yaw) - math.sin(self._yaw_rad))
        self._y_m -= radius * (math.cos(new_yaw) - math.cos(self._yaw_rad))
        self._yaw_rad = new_yaw


class RosMapPoseBridge:
    def __init__(
        self,
        *,
        live_pose: LiveMapPose,
        enabled: bool,
        map_frame: str,
        base_frame: str,
        odometry_topic: str,
        poll_hz: float = 20.0,
    ) -> None:
        self._live_pose = live_pose
        self._enabled = enabled
        self._map_frame = map_frame
        self._base_frame = base_frame
        self._odometry_topic = odometry_topic
        self._poll_period_s = 1.0 / max(1.0, poll_hz)
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._status: dict[str, Any] = {
            "enabled": enabled,
            "running": False,
            "error": None,
            "map_frame": map_frame,
            "base_frame": base_frame,
            "odometry_topic": odometry_topic,
            "latest_source": None,
            "latest_update_age_s": None,
            "ignored_odometry_frames": [],
            "odometry_anchor": None,
        }
        self._last_update_s: float | None = None
        self._odom_anchor: tuple[float, float, float, float, float, float] | None = None

    def start(self) -> None:
        if not self._enabled:
            return
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sn15-ros-map-pose-bridge", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def status(self) -> dict[str, Any]:
        with self._lock:
            payload = dict(self._status)
            payload["latest_update_age_s"] = None if self._last_update_s is None else round(monotonic() - self._last_update_s, 3)
            return payload

    def reset_anchor(self) -> None:
        self._odom_anchor = None
        self._set_status(odometry_anchor=None)

    def _run(self) -> None:
        try:
            import rclpy
            from nav_msgs.msg import Odometry
            from tf2_ros import TransformException
            from tf2_ros.buffer import Buffer
            from tf2_ros.transform_listener import TransformListener
        except Exception as exc:  # pragma: no cover - depends on host ROS environment
            self._set_status(running=False, error=f"ROS pose bridge import failed: {exc}")
            return

        node = None
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            node = rclpy.create_node("sn15_web_map_pose_bridge")
            tf_buffer = Buffer()
            TransformListener(tf_buffer, node)

            def odom_callback(msg: Odometry) -> None:
                frame_id = str(msg.header.frame_id or "")
                child_frame_id = str(msg.child_frame_id or "")
                pose = msg.pose.pose
                yaw = _yaw_from_quaternion(
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                )
                odom_x = float(pose.position.x)
                odom_y = float(pose.position.y)
                if frame_id == self._map_frame:
                    self._publish_pose(
                        odom_x,
                        odom_y,
                        yaw,
                        source="isaac_ros_map_localization",
                    )
                    return
                aligned = self._align_odometry_to_map(odom_x, odom_y, yaw, frame_id, child_frame_id)
                if aligned is not None:
                    self._publish_pose(aligned[0], aligned[1], aligned[2], source="isaac_ros_visual_slam_map")
                    return
                if frame_id != self._map_frame:
                    self._remember_ignored_odometry_frame(frame_id, child_frame_id)
                    return

            node.create_subscription(Odometry, self._odometry_topic, odom_callback, 20)
            self._set_status(running=True, error=None)
            while not self._stop.is_set():
                try:
                    transform = tf_buffer.lookup_transform(self._map_frame, self._base_frame, rclpy.time.Time())
                    translation = transform.transform.translation
                    rotation = transform.transform.rotation
                    yaw = _yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
                    aligned = self._align_odometry_to_map(float(translation.x), float(translation.y), yaw, self._map_frame, self._base_frame)
                    if aligned is not None:
                        self._publish_pose(aligned[0], aligned[1], aligned[2], source="isaac_ros_visual_slam_map")
                    else:
                        self._publish_pose(
                            float(translation.x),
                            float(translation.y),
                            yaw,
                            source="isaac_ros_map_localization",
                        )
                except TransformException as exc:
                    self._set_status(running=True, error=f"waiting for {self._map_frame}->{self._base_frame}: {exc}")
                rclpy.spin_once(node, timeout_sec=self._poll_period_s)
        except Exception as exc:  # pragma: no cover - defensive host integration guard
            self._set_status(running=False, error=f"ROS pose bridge stopped: {exc}")
        finally:
            if node is not None:
                node.destroy_node()

    def _publish_pose(self, x_m: float, y_m: float, yaw_rad: float, *, source: str) -> None:
        self._live_pose.set_pose(x_m, y_m, yaw_rad, source=source)
        self._last_update_s = monotonic()
        self._set_status(running=True, error=None, latest_source=source)

    def _set_status(self, **updates: Any) -> None:
        with self._lock:
            self._status.update(updates)

    def _remember_ignored_odometry_frame(self, frame_id: str, child_frame_id: str) -> None:
        item = f"{frame_id}->{child_frame_id}"
        with self._lock:
            frames = list(self._status.get("ignored_odometry_frames", []))
            if item not in frames:
                frames.append(item)
            self._status["ignored_odometry_frames"] = frames[-8:]

    def _align_odometry_to_map(self, odom_x: float, odom_y: float, odom_yaw: float, frame_id: str, child_frame_id: str) -> tuple[float, float, float] | None:
        if child_frame_id and child_frame_id != self._base_frame:
            return None
        if self._odom_anchor is None:
            pose = self._live_pose.status()
            if not pose.get("available") or pose.get("x_m") is None or pose.get("y_m") is None:
                return None
            if pose.get("source") not in ("manual_start_confirmed", "manual_estimate", "isaac_ros_visual_slam_map"):
                return None
            self._odom_anchor = (
                odom_x,
                odom_y,
                odom_yaw,
                float(pose["x_m"]),
                float(pose["y_m"]),
                float(pose.get("yaw_rad") or 0.0),
            )
            self._set_status(odometry_anchor=f"{frame_id}->{child_frame_id}")
        anchor_odom_x, anchor_odom_y, anchor_odom_yaw, anchor_map_x, anchor_map_y, anchor_map_yaw = self._odom_anchor
        dx = odom_x - anchor_odom_x
        dy = odom_y - anchor_odom_y
        yaw_offset = anchor_map_yaw - anchor_odom_yaw
        cos_yaw = math.cos(yaw_offset)
        sin_yaw = math.sin(yaw_offset)
        map_x = anchor_map_x + dx * cos_yaw - dy * sin_yaw
        map_y = anchor_map_y + dx * sin_yaw + dy * cos_yaw
        return map_x, map_y, odom_yaw + yaw_offset


class TeleopDrive:
    def __init__(
        self,
        *,
        real_drive: bool,
        arm_token: str,
        drive_confirm: str,
        max_linear_mps: float,
        max_angular_radps: float,
        watchdog_timeout_s: float,
        drive_config: FourInchDriveConfig | None = None,
        survey_recorder: TeleopSurveyRecorder | None = None,
        live_pose: LiveMapPose | None = None,
    ) -> None:
        self.real_drive = real_drive
        self.max_linear_mps = max_linear_mps
        self.max_angular_radps = max_angular_radps
        self.watchdog_timeout_s = watchdog_timeout_s
        self.drive_config = drive_config or FourInchDriveConfig(max_wheel_rpm=80)
        self._lock = threading.Lock()
        self._transport: CanalystTransport | None = None
        self._last_command_s = monotonic()
        self._last_sent_s = 0.0
        self._last_command = VelocityCommand(0.0, 0.0)
        self._armed = False
        self._stop = threading.Event()
        self._watchdog: threading.Thread | None = None
        self._journal: list[dict[str, Any]] = []
        self._survey_recorder = survey_recorder
        self._live_pose = live_pose

        if real_drive:
            if arm_token != "ARM_SN15_DRIVE" or drive_confirm != "ROAST_COMPATIBLE_MOTION":
                raise ValueError("real drive requires --arm-token ARM_SN15_DRIVE and --drive-confirm ROAST_COMPATIBLE_MOTION")
            self._transport = CanalystTransport(CanalystTransportConfig(flush_timeout_s=None))

    def start(self) -> None:
        if self.real_drive and self._transport is not None:
            self._transport.open()
            send_motor_enable_sequence(self._transport, self.drive_config.motor_can_id, self.drive_config.can_frame_repeats)
            self._send_rpm(RpmCommand(0, 0), reason="startup_zero")
        self._armed = True
        self._stop.clear()
        self._watchdog = threading.Thread(target=self._watchdog_loop, name="sn15-teleop-watchdog", daemon=True)
        self._watchdog.start()

    def close(self) -> None:
        self._stop.set()
        self.command(0.0, 0.0, source="shutdown")
        if self._watchdog:
            self._watchdog.join(timeout=1.0)
        if self.real_drive and self._transport is not None:
            self._send_rpm(RpmCommand(0, 0), reason="shutdown_zero")
            send_motor_disable(self._transport, self.drive_config.motor_can_id, self.drive_config.can_frame_repeats)
            self._transport.close()
        self._armed = False

    def command(self, linear_mps: float, angular_radps: float, *, source: str) -> dict[str, Any]:
        linear = _clamp(float(linear_mps), -self.max_linear_mps, self.max_linear_mps)
        angular = _clamp(float(angular_radps), -self.max_angular_radps, self.max_angular_radps)
        command = VelocityCommand(linear, angular)
        rpm = twist_to_rpm(command, self.drive_config)
        with self._lock:
            now_s = monotonic()
            duplicate_websocket_zero = (
                source == "websocket"
                and command.linear_mps == 0.0
                and command.angular_radps == 0.0
                and self._last_command.linear_mps == 0.0
                and self._last_command.angular_radps == 0.0
                and now_s - self._last_sent_s < 0.25
            )
            if duplicate_websocket_zero:
                self._last_command_s = now_s
                return self.status_locked()
            self._last_command = command
            self._last_command_s = now_s
            if self._live_pose is not None:
                self._live_pose.update_command(command)
            self._send_rpm(rpm, reason=source)
            if self._survey_recorder is not None:
                self._survey_recorder.observe_command(command, rpm, source=source, real_drive=self.real_drive)
            return self.status_locked()

    def stop(self, *, reason: str = "operator_stop") -> dict[str, Any]:
        return self.command(0.0, 0.0, source=reason)

    def status(self) -> dict[str, Any]:
        with self._lock:
            return self.status_locked()

    def status_locked(self) -> dict[str, Any]:
        return {
            "real_drive": self.real_drive,
            "armed": self._armed,
            "watchdog_age_s": round(monotonic() - self._last_command_s, 3),
            "last_command": asdict(self._last_command),
            "last_sent_s": self._last_sent_s,
            "journal_tail": self._journal[-5:],
        }

    def _watchdog_loop(self) -> None:
        while not self._stop.wait(0.05):
            with self._lock:
                if monotonic() - self._last_command_s > self.watchdog_timeout_s:
                    if self._last_command.linear_mps != 0.0 or self._last_command.angular_radps != 0.0:
                        self._last_command = VelocityCommand(0.0, 0.0)
                        if self._live_pose is not None:
                            self._live_pose.update_command(self._last_command)
                        self._send_rpm(RpmCommand(0, 0), reason="watchdog_timeout")

    def _send_rpm(self, command: RpmCommand, *, reason: str) -> None:
        entry = {
            "time_s": round(time(), 3),
            "reason": reason,
            "left_rpm": command.left_rpm,
            "right_rpm": command.right_rpm,
            "real_drive": self.real_drive,
        }
        self._journal.append(entry)
        if len(self._journal) > 50:
            self._journal = self._journal[-50:]
        self._last_sent_s = monotonic()
        if not self.real_drive:
            return
        if self._transport is None:
            raise RuntimeError("real drive transport was not created")
        send_repeated_frame(
            self._transport,
            encode_dual_velocity_frame(command, self.drive_config.motor_can_id),
            repeats=self.drive_config.can_frame_repeats,
        )


class NavigationMissionManager:
    REQUIRED_CONFIRM = "SN15_AUTONOMOUS_ROUND_TRIP"
    LOCALIZED_POSE_SOURCES = {"isaac_ros_map_localization", "isaac_ros_visual_slam_map"}
    FORWARD_BLOCKED_MESSAGE = "static footprint test reports the forward corridor is blocked"
    MIN_START_OBSTACLE_CLEARANCE_M = 0.65
    HARD_STOP_OBSTACLE_M = 0.45
    MIN_STEREO_RATE_HZ = 4.0
    MAX_STEREO_AGE_S = 1.5
    HARD_MAX_STEREO_AGE_S = 3.0
    MAX_STEREO_GAP_S = 2.0
    MAX_POSE_JUMP_M = 0.75
    MAX_POSE_YAW_JUMP_RAD = 1.2
    RECOVERY_MAX_ATTEMPTS = 3
    RECOVERY_OBSTACLE_WAIT_S = 2.0
    RECOVERY_WAIT_POLL_S = 0.1
    RECOVERY_TURN_RAD = 0.35
    RECOVERY_RECHECK_SETTLE_S = 0.35

    def __init__(
        self,
        *,
        config: WebTeleopConfig,
        vision: LiveVisionState,
        drive: TeleopDrive,
        survey_recorder: TeleopSurveyRecorder,
        live_pose: LiveMapPose,
    ) -> None:
        self._config = config
        self._vision = vision
        self._drive = drive
        self._survey_recorder = survey_recorder
        self._live_pose = live_pose
        self._lock = threading.Lock()
        self._mission_thread: threading.Thread | None = None
        self._cancel = threading.Event()
        self._pause = threading.Event()
        self._status: dict[str, Any] = {
            "state": "idle",
            "message": "no navigation mission has been requested",
            "gate_failures": [],
            "updated_s": time(),
        }

    def status(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._status)

    def owns_drive(self) -> bool:
        with self._lock:
            return self._status.get("state") in {"accepted", "executing", "recovering", "paused"}

    def manual_drive_allowed(self) -> bool:
        return not self.owns_drive()

    def preflight_status(self) -> dict[str, Any]:
        failures = self._gate_failures()
        return {
            "ready": not failures,
            "gate_failures": failures,
            "updated_s": time(),
        }

    def emergency_stop(self) -> dict[str, Any]:
        self._cancel.set()
        self._pause.clear()
        self._drive.stop(reason="navigation_emergency_stop")
        with self._lock:
            self._status = {
                **self._status,
                "state": "emergency_stopped",
                "message": "emergency stop requested; drive command forced to zero",
                "updated_s": time(),
            }
            return dict(self._status)

    def pause(self) -> dict[str, Any]:
        self._pause.set()
        self._drive.stop(reason="navigation_pause")
        with self._lock:
            self._status = {
                **self._status,
                "state": "paused",
                "message": "navigation mission paused; drive command forced to zero",
                "updated_s": time(),
            }
            return dict(self._status)

    def resume(self) -> dict[str, Any]:
        if self._mission_thread is not None and self._mission_thread.is_alive():
            self._pause.clear()
            with self._lock:
                self._status = {
                    **self._status,
                    "state": "executing",
                    "message": "navigation mission resumed",
                    "updated_s": time(),
                }
                return dict(self._status)
        with self._lock:
            self._status = {
                **self._status,
                "state": "idle",
                "message": "resume requested, but no active navigation mission is paused",
                "updated_s": time(),
            }
            return dict(self._status)

    def start_round_trip(self, *, home: MapPoint, goal: MapPoint, robot_radius_m: float, snap_radius_m: float) -> dict[str, Any]:
        gate_failures = self._gate_failures()
        if not gate_failures and self._mission_thread is not None and self._mission_thread.is_alive():
            gate_failures.append("a navigation mission is already active")
        canonical_dir = Path(self._config.canonical_map_dir)
        annotations = load_annotations(canonical_dir)
        _grid, metadata = load_canonical_grid(canonical_dir, annotations)
        outbound = build_path_preview(
            canonical_dir,
            home,
            goal,
            robot_radius_m=robot_radius_m,
            snap_radius_m=snap_radius_m,
            annotations=annotations,
        )
        inbound = build_path_preview(
            canonical_dir,
            outbound.goal,
            outbound.start,
            robot_radius_m=robot_radius_m,
            snap_radius_m=snap_radius_m,
            annotations=annotations,
        )
        outbound_payload = path_to_payload(outbound, metadata)
        inbound_payload = path_to_payload(inbound, metadata)
        response = {
            "state": "blocked" if gate_failures else "accepted",
            "message": "physical autonomous round-trip navigation is blocked by safety gates"
            if gate_failures
            else "round-trip navigation accepted and executing",
            "gate_failures": gate_failures,
            "outbound": outbound_payload,
            "return": inbound_payload,
            "survey_policy": {
                "mode": "disabled_during_autonomous_navigation",
                "records": [],
                "purpose": "autonomous driving prioritizes live VSLAM, local safety checks, and drive control; mapping datasets must be recorded separately",
            },
            "updated_s": time(),
        }
        with self._lock:
            self._status = response
        if not gate_failures:
            self._cancel.clear()
            self._pause.clear()
            mission_path = list(outbound.path) + list(inbound.path[1:])
            self._mission_thread = threading.Thread(target=self._execute_round_trip, args=(mission_path,), name="sn15-navigation-round-trip", daemon=True)
            self._mission_thread.start()
        return response

    def _gate_failures(self) -> list[str]:
        failures: list[str] = []
        if not self._config.autonomous_navigation:
            failures.append("server was not launched with --enable-autonomous-navigation")
        if self._config.navigation_confirm != self.REQUIRED_CONFIRM:
            failures.append(f"server was not launched with --navigation-confirm {self.REQUIRED_CONFIRM}")
        if not self._drive.real_drive:
            failures.append("drive is in dry-run mode; relaunch with real-drive only after localization is verified")
        pose = self._live_pose.status()
        if not pose.get("available"):
            failures.append("live map-frame robot pose is unavailable")
        elif pose.get("stale"):
            failures.append("live map-frame robot pose is stale")
        elif pose.get("source") not in self.LOCALIZED_POSE_SOURCES:
            failures.append("live pose is manual/dead-reckoned; require Isaac ROS map localization before autonomous driving")
        else:
            failures.extend(self._pose_health_failures(pose))
        vision = self._vision.snapshot()
        vision_status = vision.get("status", {})
        if not isinstance(vision_status, dict) or not vision_status.get("running"):
            failures.append("OAK-D vision stream is not running")
        if isinstance(vision_status, dict) and vision_status.get("error"):
            failures.append(f"OAK-D vision error: {vision_status['error']}")
        projection = vision.get("projection")
        if projection is None:
            failures.append("live depth projection is unavailable")
        else:
            nearest = projection.get("nearest_obstacle_m")
            if nearest is not None and float(nearest) < self.MIN_START_OBSTACLE_CLEARANCE_M:
                failures.append(f"nearest obstacle {float(nearest):.2f} m is below autonomous start clearance {self.MIN_START_OBSTACLE_CLEARANCE_M:.2f} m")
        grid = vision.get("grid")
        if isinstance(grid, OccupancyGrid):
            maneuver = static_maneuver_report(
                grid,
                projection=projection,
                pose=pose,
                vslam=getattr(getattr(self._vision, "vslam_publisher", None), "status", lambda: {})(),
            )
            if not maneuver.get("safe_options"):
                failures.append("static footprint test reports no safe local maneuver option")
            elif not maneuver.get("checks", {}).get("forward_clear") and not self._has_recovery_option(maneuver):
                failures.append("static footprint test reports the forward corridor is blocked and no recovery pivot is clear")
        failures.extend(self._vslam_stream_failures())
        diagnostics = build_vslam_diagnostics(
            vslam=getattr(getattr(self._vision, "vslam_publisher", None), "status", lambda: {})(),
            pose=pose,
            ros_pose_bridge={},
            vision=vision,
        )
        if not diagnostics["ready"]:
            failures.extend(diagnostics["gate_failures"])
        if self._survey_recorder.status().get("active"):
            failures.append("a manual survey is already active; stop it before starting an autonomous mission")
        return _dedupe_strings(failures)

    def _execute_round_trip(self, path: list[MapPoint]) -> None:
        try:
            index = 0
            while index < len(path) and not self._cancel.is_set():
                if self._pause.is_set():
                    self._drive.stop(reason="navigation_paused")
                    sleep(0.05)
                    continue
                safety_issue = self._navigation_safety_issue()
                if safety_issue:
                    if safety_issue == self.FORWARD_BLOCKED_MESSAGE:
                        recovery = self._attempt_local_recovery(target=path[index], attempt=index)
                        if recovery.recovered:
                            pose_after_recovery = self._live_pose.status()
                            index = self._rejoin_path_index(path, index, pose_after_recovery)
                            continue
                        safety_issue = recovery.message
                    self._cancel.set()
                    self._drive.stop(reason="navigation_safety_stop")
                    self._set_mission_status("aborted", safety_issue)
                    return
                pose = self._live_pose.status()
                target = path[index]
                dx = target.x_m - float(pose["x_m"])
                dy = target.y_m - float(pose["y_m"])
                distance = math.hypot(dx, dy)
                if distance < 0.14:
                    index += 1
                    continue
                heading = math.atan2(dy, dx)
                heading_error = _normalize_angle(heading - float(pose.get("yaw_rad") or 0.0))
                angular = _clamp(1.2 * heading_error, -self._drive.max_angular_radps, self._drive.max_angular_radps)
                linear = min(self._drive.max_linear_mps, max(0.0, 0.45 * distance))
                if abs(heading_error) > 0.65:
                    linear = 0.0
                self._drive.command(linear, angular, source="autonomous_round_trip")
                self._set_mission_status("executing", f"following waypoint {index + 1}/{len(path)}")
                sleep(0.05)
            self._drive.stop(reason="navigation_complete" if not self._cancel.is_set() else "navigation_cancelled")
            self._set_mission_status("completed" if not self._cancel.is_set() else "cancelled", "round-trip navigation completed" if not self._cancel.is_set() else "round-trip navigation cancelled")
        except Exception as exc:  # pragma: no cover - defensive hardware guard
            LOGGER.exception("navigation mission failed")
            self._drive.stop(reason="navigation_exception")
            self._set_mission_status("aborted", f"navigation mission failed: {exc}")

    def _attempt_local_recovery(self, *, target: MapPoint, attempt: int) -> RecoveryResult:
        waited = self._wait_for_forward_obstacle_clear()
        if waited.recovered or waited.message:
            return waited
        for recovery_attempt in range(1, self.RECOVERY_MAX_ATTEMPTS + 1):
            if self._cancel.is_set():
                return RecoveryResult(False, "local recovery cancelled before it could execute", attempts=recovery_attempt - 1)
            while self._pause.is_set() and not self._cancel.is_set():
                self._drive.stop(reason="navigation_recovery_paused")
                sleep(0.05)
            report = self._current_static_maneuver_report()
            if not isinstance(report, dict):
                return RecoveryResult(False, "local recovery unavailable: static maneuver report is unavailable", attempts=recovery_attempt - 1)
            checks = report.get("checks", {})
            if checks.get("forward_clear"):
                return RecoveryResult(True, "forward corridor is already clear", attempts=recovery_attempt - 1)
            option = self._select_recovery_option(report, target=target)
            if option is None:
                safe_options = ", ".join(report.get("safe_options") or []) or "none"
                return RecoveryResult(False, f"local recovery unavailable: no safe pivot option in static report ({safe_options})", attempts=recovery_attempt - 1)
            pose = self._live_pose.status()
            heading = math.atan2(target.y_m - float(pose["y_m"]), target.x_m - float(pose["x_m"]))
            heading_error = _normalize_angle(heading - float(pose.get("yaw_rad") or 0.0))
            angular = self._recovery_angular_velocity(option, heading_error=heading_error)
            if angular == 0.0:
                return RecoveryResult(False, f"local recovery unavailable: {option} produced a zero angular command", option=option, attempts=recovery_attempt - 1)
            duration_s = min(4.0, max(0.4, self.RECOVERY_TURN_RAD / max(abs(angular), 1e-6)))
            self._set_mission_status(
                "recovering",
                f"forward blocked; executing {option} recovery {recovery_attempt}/{self.RECOVERY_MAX_ATTEMPTS}",
            )
            deadline = monotonic() + duration_s
            while monotonic() < deadline and not self._cancel.is_set():
                if self._pause.is_set():
                    self._drive.stop(reason="navigation_recovery_paused")
                    sleep(0.05)
                    continue
                critical_issue = self._critical_navigation_issue()
                if critical_issue:
                    self._set_mission_status("aborted", critical_issue)
                    self._drive.stop(reason="navigation_recovery_safety_stop")
                    self._cancel.set()
                    return RecoveryResult(False, critical_issue, option=option, attempts=recovery_attempt)
                self._drive.command(0.0, angular, source="autonomous_recovery")
                sleep(0.05)
            self._drive.stop(reason="navigation_recovery_recheck")
            sleep(self.RECOVERY_RECHECK_SETTLE_S)
            issue_after_recovery = self._navigation_safety_issue()
            if not issue_after_recovery:
                self._set_mission_status("executing", "local recovery cleared the forward corridor; resuming path following")
                return RecoveryResult(True, "local recovery cleared the forward corridor; resuming path following", option=option, attempts=recovery_attempt)
            if issue_after_recovery != self.FORWARD_BLOCKED_MESSAGE:
                self._set_mission_status("aborted", issue_after_recovery)
                self._cancel.set()
                return RecoveryResult(False, issue_after_recovery, option=option, attempts=recovery_attempt)
        self._set_mission_status("aborted", "local recovery could not clear the forward corridor within bounded attempts")
        return RecoveryResult(False, "local recovery could not clear the forward corridor within bounded attempts", attempts=self.RECOVERY_MAX_ATTEMPTS)

    def _wait_for_forward_obstacle_clear(self) -> RecoveryResult:
        if self.RECOVERY_OBSTACLE_WAIT_S <= 0.0:
            return RecoveryResult(False, "", attempts=0)
        deadline = monotonic() + self.RECOVERY_OBSTACLE_WAIT_S
        self._set_mission_status(
            "recovering",
            f"forward blocked; waiting {self.RECOVERY_OBSTACLE_WAIT_S:.1f}s for obstacle to clear before side recovery",
        )
        while monotonic() < deadline and not self._cancel.is_set():
            if self._pause.is_set():
                self._drive.stop(reason="navigation_recovery_paused")
                sleep(0.05)
                continue
            critical_issue = self._critical_navigation_issue()
            if critical_issue:
                self._set_mission_status("aborted", critical_issue)
                self._drive.stop(reason="navigation_recovery_safety_stop")
                self._cancel.set()
                return RecoveryResult(False, critical_issue, attempts=0)
            self._drive.stop(reason="navigation_obstacle_wait")
            issue = self._navigation_safety_issue()
            if not issue:
                self._set_mission_status("executing", "obstacle cleared during wait; resuming path following")
                return RecoveryResult(True, "obstacle cleared during wait; resuming path following", attempts=0)
            if issue != self.FORWARD_BLOCKED_MESSAGE:
                self._set_mission_status("aborted", issue)
                self._cancel.set()
                return RecoveryResult(False, issue, attempts=0)
            sleep(self.RECOVERY_WAIT_POLL_S)
        if self._cancel.is_set():
            return RecoveryResult(False, "local recovery cancelled while waiting for obstacle to clear", attempts=0)
        return RecoveryResult(False, "", attempts=0)

    def _current_static_maneuver_report(self) -> dict[str, Any] | None:
        snap = self._vision.snapshot()
        grid = snap.get("grid")
        if not isinstance(grid, OccupancyGrid):
            return None
        return static_maneuver_report(
            grid,
            projection=snap.get("projection"),
            pose=self._live_pose.status(),
            vslam=getattr(getattr(self._vision, "vslam_publisher", None), "status", lambda: {})(),
        )

    def _select_recovery_option(self, report: dict[str, Any], *, target: MapPoint) -> str | None:
        safe_options = set(report.get("safe_options") or [])
        if not safe_options:
            return None
        pose = self._live_pose.status()
        heading = math.atan2(target.y_m - float(pose["y_m"]), target.x_m - float(pose["x_m"]))
        heading_error = _normalize_angle(heading - float(pose.get("yaw_rad") or 0.0))
        preferred_side = "left_pivot" if heading_error >= 0.0 else "right_pivot"
        alternate_side = "right_pivot" if preferred_side == "left_pivot" else "left_pivot"
        if preferred_side in safe_options:
            return preferred_side
        if alternate_side in safe_options:
            return alternate_side
        if "turn_in_place" in safe_options:
            return "turn_in_place"
        return None

    def _has_recovery_option(self, report: dict[str, Any]) -> bool:
        safe_options = set(report.get("safe_options") or [])
        return bool(safe_options.intersection({"turn_in_place", "left_pivot", "right_pivot"}))

    def _recovery_angular_velocity(self, option: str, *, heading_error: float) -> float:
        if option == "left_pivot":
            return self._drive.max_angular_radps
        if option == "right_pivot":
            return -self._drive.max_angular_radps
        if option == "turn_in_place":
            direction = 1.0 if heading_error >= 0.0 else -1.0
            return direction * self._drive.max_angular_radps
        return 0.0

    def _rejoin_path_index(self, path: list[MapPoint], current_index: int, pose: dict[str, Any]) -> int:
        if not pose.get("available") or pose.get("x_m") is None or pose.get("y_m") is None:
            return current_index
        x_m = float(pose["x_m"])
        y_m = float(pose["y_m"])
        search_end = min(len(path), current_index + 25)
        if current_index >= search_end:
            return current_index
        best_index = min(
            range(current_index, search_end),
            key=lambda idx: math.hypot(path[idx].x_m - x_m, path[idx].y_m - y_m),
        )
        return max(current_index, best_index)

    def _navigation_safety_issue(self) -> str:
        pose = self._live_pose.status()
        if not pose.get("available") or pose.get("stale") or pose.get("x_m") is None or pose.get("y_m") is None:
            return "live map-frame pose became unavailable or stale"
        if pose.get("source") not in self.LOCALIZED_POSE_SOURCES:
            return "live pose source is no longer Isaac ROS VSLAM/map localization"
        pose_failures = self._pose_health_failures(pose)
        if pose_failures:
            return pose_failures[0]
        vslam_failures = self._vslam_stream_failures()
        if vslam_failures:
            return vslam_failures[0]
        snap = self._vision.snapshot()
        diagnostics = build_vslam_diagnostics(
            vslam=getattr(getattr(self._vision, "vslam_publisher", None), "status", lambda: {})(),
            pose=pose,
            ros_pose_bridge={},
            vision=snap,
        )
        if not diagnostics["ready"]:
            return diagnostics["gate_failures"][0]
        projection = snap.get("projection")
        if not projection:
            return "live depth projection became unavailable"
        grid = snap.get("grid")
        if isinstance(grid, OccupancyGrid):
            maneuver = static_maneuver_report(
                grid,
                projection=projection,
                pose=pose,
                vslam=getattr(getattr(self._vision, "vslam_publisher", None), "status", lambda: {})(),
            )
            if not maneuver.get("checks", {}).get("forward_clear"):
                return self.FORWARD_BLOCKED_MESSAGE
            if not maneuver.get("safe_options"):
                return "static footprint test reports no safe local maneuver option"
        nearest = projection.get("nearest_obstacle_m")
        if nearest is not None and float(nearest) < self.HARD_STOP_OBSTACLE_M:
            return f"nearest obstacle {float(nearest):.2f} m is inside hard-stop distance {self.HARD_STOP_OBSTACLE_M:.2f} m"
        return ""

    def _critical_navigation_issue(self) -> str:
        pose = self._live_pose.status()
        if not pose.get("available") or pose.get("stale") or pose.get("x_m") is None or pose.get("y_m") is None:
            return "live map-frame pose became unavailable or stale"
        if pose.get("source") not in self.LOCALIZED_POSE_SOURCES:
            return "live pose source is no longer Isaac ROS VSLAM/map localization"
        pose_failures = self._pose_health_failures(pose)
        if pose_failures:
            return pose_failures[0]
        vslam_failures = self._vslam_stream_failures()
        if vslam_failures:
            return vslam_failures[0]
        snap = self._vision.snapshot()
        projection = snap.get("projection")
        if not projection:
            return "live depth projection became unavailable"
        nearest = projection.get("nearest_obstacle_m")
        if nearest is not None and float(nearest) < self.HARD_STOP_OBSTACLE_M:
            return f"nearest obstacle {float(nearest):.2f} m is inside hard-stop distance {self.HARD_STOP_OBSTACLE_M:.2f} m"
        return ""

    def _pose_health_failures(self, pose: dict[str, Any]) -> list[str]:
        failures: list[str] = []
        jump_m = float(pose.get("last_observation_delta_m") or 0.0)
        yaw_jump = float(pose.get("last_observation_yaw_delta_rad") or 0.0)
        if jump_m > self.MAX_POSE_JUMP_M:
            failures.append(f"live VSLAM pose jumped {jump_m:.2f} m; localization is not stable enough for autonomous driving")
        if yaw_jump > self.MAX_POSE_YAW_JUMP_RAD:
            failures.append(f"live VSLAM yaw jumped {yaw_jump:.2f} rad; localization is not stable enough for autonomous driving")
        return failures

    def _vslam_stream_failures(self) -> list[str]:
        publisher = getattr(self._vision, "vslam_publisher", None)
        if publisher is None or not getattr(publisher, "enabled", False):
            return []
        status = publisher.status()
        failures: list[str] = []
        if not status.get("started"):
            failures.append("live Isaac ROS VSLAM publisher has not started")
        if not status.get("isaac_running"):
            failures.append("Isaac ROS Visual SLAM process is not running")
        stereo_age = status.get("stereo_age_s")
        stereo_rate = float(status.get("stereo_rate_hz") or 0.0)
        max_gap = float(status.get("max_recent_stereo_interval_s") or 0.0)
        if stereo_age is None:
            failures.append("live Isaac ROS stereo stream has not published synchronized frames yet")
        elif float(stereo_age) > self.HARD_MAX_STEREO_AGE_S:
            failures.append(f"live Isaac ROS stereo stream is hard-stale: {float(stereo_age):.2f} s since last pair")
        elif float(stereo_age) > self.MAX_STEREO_AGE_S and stereo_rate < self.MIN_STEREO_RATE_HZ:
            failures.append(f"live Isaac ROS stereo stream is stale: {float(stereo_age):.2f} s since last pair")
        if stereo_rate < self.MIN_STEREO_RATE_HZ:
            failures.append(f"live Isaac ROS stereo rate is too low: {stereo_rate:.2f} Hz")
        if max_gap > self.MAX_STEREO_GAP_S:
            failures.append(f"live Isaac ROS stereo stream has recent {max_gap:.2f} s frame gap")
        return failures

    def _set_mission_status(self, state: str, message: str) -> None:
        with self._lock:
            self._status = {**self._status, "state": state, "message": message, "updated_s": time()}


def create_app(config: WebTeleopConfig) -> FastAPI:
    survey_recorder = TeleopSurveyRecorder(Path(config.survey_root))
    live_pose = LiveMapPose()
    _restore_live_pose(live_pose, Path(config.canonical_map_dir))
    live_vslam = LiveIsaacVslamPublisher(enabled=config.live_isaac_vslam)
    vision = LiveVisionState(_make_source(config), survey_recorder=survey_recorder, vslam_publisher=live_vslam)
    ros_pose_bridge = RosMapPoseBridge(
        live_pose=live_pose,
        enabled=config.ros_pose_bridge,
        map_frame=config.ros_map_frame,
        base_frame=config.ros_base_frame,
        odometry_topic=config.ros_vslam_odometry_topic,
    )
    drive = TeleopDrive(
        real_drive=config.real_drive,
        arm_token=config.arm_token,
        drive_confirm=config.drive_confirm,
        max_linear_mps=config.max_linear_mps,
        max_angular_radps=config.max_angular_radps,
        watchdog_timeout_s=config.watchdog_timeout_s,
        survey_recorder=survey_recorder,
        live_pose=live_pose,
    )
    navigation = NavigationMissionManager(
        config=config,
        vision=vision,
        drive=drive,
        survey_recorder=survey_recorder,
        live_pose=live_pose,
    )
    root_dir = Path.cwd()
    robot_stack = RobotStackManager(root_dir=root_dir)
    assignment_stack = RobotStackManager(root_dir=root_dir, launch_script=root_dir / "scripts" / "launch_patrol_assignment_stack")
    patrol_points = PatrolPointsManager(root_dir=root_dir)
    service_robot = PatrolServiceManager(enabled_tables_provider=patrol_points.enabled_table_names)

    @asynccontextmanager
    async def lifespan(_: FastAPI):
        vision.start()
        ros_pose_bridge.start()
        drive.start()
        try:
            yield
        finally:
            drive.close()
            ros_pose_bridge.stop()
            live_vslam.close()
            vision.stop()

    app = FastAPI(title="SN15", version="0.1.0", lifespan=lifespan)

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html")

    @app.get("/api/status")
    async def status() -> JSONResponse:
        return JSONResponse(
            {
                "config": {**asdict(config), "arm_token": "***" if config.arm_token else ""},
                "drive": drive.status(),
                "pose": live_pose.status(),
                "ros_pose_bridge": ros_pose_bridge.status(),
                "live_isaac_vslam": live_vslam.status(),
                "vslam_diagnostics": build_vslam_diagnostics(
                    vslam=live_vslam.status(),
                    pose=live_pose.status(),
                    ros_pose_bridge=ros_pose_bridge.status(),
                    vision=vision.snapshot(),
                ),
                "navigation": navigation.status(),
                "navigation_preflight": navigation.preflight_status(),
                "robot_stack": robot_stack.status(),
                "service_robot": service_robot.status(),
                "vision": _json_safe_vision(vision.snapshot()),
                "survey": survey_recorder.status(),
            }
        )

    @app.get("/api/maps")
    async def maps() -> JSONResponse:
        current = load_canonical_map(Path(config.canonical_map_dir))
        if not current.get("available"):
            return JSONResponse({"maps": []})
        metadata = current["metadata"]
        return JSONResponse(
            {
                "maps": [
                    {
                        "survey_name": metadata.get("source_survey", "static_floor_map"),
                        "map_kind": "static_map",
                        "display_name": metadata.get("source_survey", "Static floor map"),
                        "survey_dir": str(config.canonical_map_dir),
                        "image_url": "/api/canonical-map/image",
                        "report_url": "/api/canonical-map",
                        "generated_time_s": Path(config.canonical_map_dir).stat().st_mtime,
                        "duration_s": None,
                        "frame_counts": {},
                        "processed_depth_frames": None,
                        "occupied_points": None,
                        "trajectory_length_m": None,
                        "estimated_loop_closure_error_m": None,
                        "map_width_px": metadata.get("width_px"),
                        "map_height_px": metadata.get("height_px"),
                    }
                ]
            }
        )

    @app.get("/api/vslam/diagnostics")
    async def vslam_diagnostics() -> JSONResponse:
        return JSONResponse(
            build_vslam_diagnostics(
                vslam=live_vslam.status(),
                pose=live_pose.status(),
                ros_pose_bridge=ros_pose_bridge.status(),
                vision=vision.snapshot(),
            )
        )

    @app.get("/api/vslam/validation")
    async def vslam_validation() -> JSONResponse:
        diagnostics = build_vslam_diagnostics(
            vslam=live_vslam.status(),
            pose=live_pose.status(),
            ros_pose_bridge=ros_pose_bridge.status(),
            vision=vision.snapshot(),
        )
        pose = live_pose.status()
        return JSONResponse(
            {
                **diagnostics,
                "stationary_check": {
                    "ready": diagnostics["ready"] and float(pose.get("recent_motion_m") or 0.0) < 0.05,
                    "recent_motion_m": pose.get("recent_motion_m"),
                    "recent_observations": pose.get("recent_observations"),
                    "instruction": "keep the robot still for 5 seconds; recent motion should stay below 0.05m before starting the measured 1m validation",
                },
                "measured_motion_check": {
                    "required": True,
                    "instruction": "teleop the robot slowly forward exactly 1.00m from a floor marker; measured map displacement must be within 0.05m and yaw error below 15 degrees",
                },
                "loop_check": {
                    "required": True,
                    "instruction": "complete a closed loop and return to the same marker before autonomous round-trip use; dynamic obstacles should be removed during validation",
                },
            }
        )

    @app.get("/api/canonical-map")
    async def canonical_map() -> JSONResponse:
        return JSONResponse(load_canonical_map(Path(config.canonical_map_dir)))

    @app.get("/api/canonical-map/image")
    async def canonical_map_image() -> Response:
        map_path = Path(config.canonical_map_dir)
        if map_path.suffix.lower() in {".yaml", ".yml"}:
            metadata = load_ros_static_map_metadata(map_path)
            image = Image.open(metadata["_image_path"]).convert("L")
            output = io.BytesIO()
            image.save(output, format="PNG")
            return Response(output.getvalue(), media_type="image/png")
        image_path = map_path / "map.png"
        if not image_path.exists():
            return FileResponse(STATIC_DIR / "missing-map.png", status_code=404)
        return FileResponse(image_path)

    @app.get("/api/canonical-map/annotations")
    async def get_map_annotations() -> JSONResponse:
        try:
            annotations = load_annotations(Path(config.canonical_map_dir))
        except MapContractError as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)
        return JSONResponse(annotations_to_payload(annotations))

    @app.put("/api/canonical-map/annotations")
    async def put_map_annotations(payload: dict[str, Any]) -> JSONResponse:
        try:
            annotations = annotations_from_payload({"format": payload.get("format"), "zones": payload.get("zones", []), "goals": payload.get("goals", [])})
            path = save_annotations(Path(config.canonical_map_dir), annotations)
        except (KeyError, TypeError, ValueError, MapContractError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)
        return JSONResponse({"saved": True, "path": str(path), **annotations_to_payload(annotations)})

    @app.post("/api/canonical-map/plan")
    async def plan_on_canonical_map(payload: dict[str, Any]) -> JSONResponse:
        try:
            canonical_dir = Path(config.canonical_map_dir)
            annotations = load_annotations(canonical_dir)
            _grid, metadata = load_canonical_grid(canonical_dir, annotations)
            start = _map_point_from_request(payload.get("start", {}), metadata)
            goal = _map_point_from_request(payload.get("goal", {}), metadata)
            robot_radius_m = float(payload.get("robot_radius_m", 0.40))
            snap_radius_m = float(payload.get("snap_radius_m", 0.75))
            preview = build_path_preview(
                canonical_dir,
                start,
                goal,
                robot_radius_m=robot_radius_m,
                snap_radius_m=snap_radius_m,
                annotations=annotations,
            )
            return JSONResponse(path_to_payload(preview, metadata))
        except (KeyError, TypeError, ValueError, MapContractError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.get("/api/navigation/status")
    async def navigation_status() -> JSONResponse:
        return JSONResponse(navigation.status())

    @app.get("/api/navigation/preflight")
    async def navigation_preflight() -> JSONResponse:
        return JSONResponse(navigation.preflight_status())

    @app.get("/api/static-maneuver-test")
    async def static_maneuver_test() -> JSONResponse:
        snap = vision.snapshot()
        grid = snap.get("grid")
        if not isinstance(grid, OccupancyGrid):
            return JSONResponse({"ready": False, "error": "live local occupancy grid is unavailable"}, status_code=503)
        return JSONResponse(
            static_maneuver_report(
                grid,
                projection=snap.get("projection"),
                pose=live_pose.status(),
                vslam=live_vslam.status(),
            )
        )

    @app.post("/api/navigation/round-trip")
    async def navigation_round_trip(payload: dict[str, Any]) -> JSONResponse:
        try:
            canonical_dir = Path(config.canonical_map_dir)
            _grid, metadata = load_canonical_grid(canonical_dir, load_annotations(canonical_dir))
            pose = live_pose.status()
            if "home" in payload:
                home = _map_point_from_request(payload.get("home", {}), metadata)
            elif pose.get("available") and pose.get("x_m") is not None and pose.get("y_m") is not None:
                home = MapPoint(float(pose["x_m"]), float(pose["y_m"]))
            else:
                raise MapContractError("home point is required until live map-frame pose is available")
            goal = _map_point_from_request(payload.get("goal", {}), metadata)
            robot_radius_m = float(payload.get("robot_radius_m", 0.40))
            snap_radius_m = float(payload.get("snap_radius_m", 0.75))
            result = navigation.start_round_trip(
                home=home,
                goal=goal,
                robot_radius_m=robot_radius_m,
                snap_radius_m=snap_radius_m,
            )
            return JSONResponse(result, status_code=409 if result["state"] == "blocked" else 200)
        except (KeyError, TypeError, ValueError, MapContractError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.post("/api/navigation/emergency-stop")
    async def navigation_emergency_stop() -> JSONResponse:
        return JSONResponse(navigation.emergency_stop())

    @app.post("/api/navigation/pause")
    async def navigation_pause() -> JSONResponse:
        return JSONResponse(navigation.pause())

    @app.post("/api/navigation/resume")
    async def navigation_resume() -> JSONResponse:
        return JSONResponse(navigation.resume(), status_code=409)

    @app.get("/api/robot-stack/status")
    async def robot_stack_status() -> JSONResponse:
        return JSONResponse(await run_in_threadpool(robot_stack.status, check_graph=True))

    @app.post("/api/robot-stack/start")
    async def robot_stack_start() -> JSONResponse:
        return JSONResponse(robot_stack.start())

    @app.post("/api/robot-stack/kill")
    async def robot_stack_kill() -> JSONResponse:
        result = robot_stack.kill()
        service_robot.reset_status("robot stack was killed from the dashboard")
        return JSONResponse(result)

    @app.get("/api/assignment-stack/status")
    async def assignment_stack_status() -> JSONResponse:
        return JSONResponse(await run_in_threadpool(assignment_stack.status, check_graph=True))

    @app.post("/api/assignment-stack/start")
    async def assignment_stack_start() -> JSONResponse:
        return JSONResponse(assignment_stack.start())

    @app.post("/api/assignment-stack/kill")
    async def assignment_stack_kill() -> JSONResponse:
        return JSONResponse(assignment_stack.kill())

    @app.get("/api/service-robot/patrol-points")
    async def get_service_robot_patrol_points() -> JSONResponse:
        try:
            return JSONResponse(patrol_points.load())
        except (OSError, ValueError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.put("/api/service-robot/patrol-points")
    async def put_service_robot_patrol_points(payload: dict[str, Any]) -> JSONResponse:
        try:
            return JSONResponse(patrol_points.save(payload))
        except (OSError, TypeError, ValueError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.post("/api/service-robot/patrol-points/reload")
    async def reload_service_robot_patrol_points() -> JSONResponse:
        result = patrol_points.reload()
        return JSONResponse(result, status_code=200 if result.get("state") != "error" else 409)

    @app.get("/api/service-robot/status")
    async def service_robot_status() -> JSONResponse:
        return JSONResponse(await run_in_threadpool(service_robot.status, check_graph=True))

    @app.post("/api/service-robot/patrol/start")
    async def service_robot_patrol_start() -> JSONResponse:
        return JSONResponse(service_robot.start_patrol())

    @app.post("/api/service-robot/patrol/stop")
    async def service_robot_patrol_stop() -> JSONResponse:
        return JSONResponse(service_robot.stop())

    @app.post("/api/service-robot/kitchen")
    async def service_robot_kitchen() -> JSONResponse:
        return JSONResponse(service_robot.go_kitchen())

    @app.post("/api/service-robot/counter")
    async def service_robot_counter() -> JSONResponse:
        return JSONResponse(service_robot.go_counter())

    @app.post("/api/service-robot/cancel-service-resume-patrol")
    async def service_robot_cancel_service_resume_patrol() -> JSONResponse:
        return JSONResponse(service_robot.cancel_service_resume_patrol())

    @app.post("/api/service-robot/service")
    async def service_robot_service(payload: dict[str, Any]) -> JSONResponse:
        try:
            raw_tables = payload.get("tables", [])
            if isinstance(raw_tables, str):
                tables = [raw_tables]
            else:
                tables = list(raw_tables)
            return JSONResponse(service_robot.service_mode(str(payload.get("mode", "")), tables))
        except (TypeError, ValueError) as exc:
            return JSONResponse({"error": str(exc), **service_robot.status()}, status_code=400)

    @app.get("/api/canonical-map/suggested-plan")
    async def suggested_plan() -> JSONResponse:
        try:
            canonical_dir = Path(config.canonical_map_dir)
            annotations = load_annotations(canonical_dir)
            _grid, metadata = load_canonical_grid(canonical_dir, annotations)
            preview = suggest_path_preview(canonical_dir, robot_radius_m=0.40, annotations=annotations)
            return JSONResponse(path_to_payload(preview, metadata))
        except (KeyError, TypeError, ValueError, MapContractError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.get("/api/live-pose")
    async def get_live_pose() -> JSONResponse:
        return JSONResponse({**live_pose.status(), "ros_pose_bridge": ros_pose_bridge.status()})

    @app.post("/api/live-pose")
    async def set_live_pose(payload: dict[str, Any]) -> JSONResponse:
        try:
            canonical_dir = Path(config.canonical_map_dir)
            metadata = load_canonical_map(canonical_dir).get("metadata", {})
            if "pixel_x" in payload and "pixel_y" in payload:
                point = pixel_to_world(metadata, float(payload["pixel_x"]), float(payload["pixel_y"]))
                x_m = point.x_m
                y_m = point.y_m
            else:
                x_m = float(payload["x_m"])
                y_m = float(payload["y_m"])
            yaw_rad = float(payload.get("yaw_rad", 0.0))
            status = live_pose.set_pose(x_m, y_m, yaw_rad, source=str(payload.get("source", "manual_estimate")))
            ros_pose_bridge.reset_anchor()
            _save_live_pose(Path(config.canonical_map_dir), status)
            return JSONResponse(status)
        except (KeyError, TypeError, ValueError, MapContractError) as exc:
            return JSONResponse({"error": str(exc)}, status_code=400)

    @app.websocket("/ws/control")
    async def control_socket(websocket: WebSocket) -> None:
        await websocket.accept()
        await websocket.send_json({"type": "state", "drive": drive.status()})
        try:
            while True:
                message = await websocket.receive_text()
                payload = json.loads(message)
                message_type = payload.get("type")
                if message_type == "teleop":
                    if navigation.manual_drive_allowed():
                        state = drive.command(payload.get("linear", 0.0), payload.get("angular", 0.0), source="websocket")
                    else:
                        state = {**drive.status(), "ignored": "autonomous_navigation_active"}
                elif message_type == "stop":
                    reason = str(payload.get("reason", "websocket_stop"))
                    if reason in {"emergency_stop", "navigation_emergency_stop"}:
                        navigation.emergency_stop()
                        state = drive.status()
                    elif navigation.manual_drive_allowed():
                        state = drive.stop(reason=reason)
                    else:
                        state = {**drive.status(), "ignored": "autonomous_navigation_active"}
                elif message_type == "record_start":
                    snap = vision.snapshot()
                    capabilities = snap["status"].get("capabilities", {}) if isinstance(snap["status"], dict) else {}
                    state = drive.status()
                    if not navigation.manual_drive_allowed():
                        await websocket.send_json({"type": "survey", "survey": {**survey_recorder.status(), "ignored": "autonomous_navigation_active"}})
                        continue
                    survey = survey_recorder.start(
                        calibration_json=vision._calibration_json,
                        capabilities=capabilities,
                    )
                    await websocket.send_json({"type": "survey", "survey": survey})
                    continue
                elif message_type == "record_stop":
                    state = drive.status()
                    survey = survey_recorder.stop()
                    await websocket.send_json({"type": "survey", "survey": survey})
                    continue
                else:
                    state = drive.status()
                await websocket.send_json({"type": "state", "drive": state, "survey": survey_recorder.status()})
        except WebSocketDisconnect:
            if navigation.manual_drive_allowed():
                drive.stop(reason="websocket_disconnect")
        except Exception:
            if navigation.manual_drive_allowed():
                drive.stop(reason="websocket_error")
            raise

    @app.websocket("/ws/stream")
    async def stream_socket(websocket: WebSocket) -> None:
        await websocket.accept()
        send_video = websocket.query_params.get("video") in {"1", "true", "yes", "on"}
        send_map = websocket.query_params.get("map") in {"1", "true", "yes", "on"}
        await websocket.send_json({"type": "stream_config", "video": send_video, "map": send_map})
        min_period_s = 1.0 / max(config.stream_hz, 0.1)
        map_period_s = 1.0 / max(config.map_hz, 0.1)
        last_rgb_seq = -1
        last_map_seq = -1
        last_map_sent_s = 0.0
        last_telemetry_sent_s = 0.0
        telemetry_period_s = 0.5
        try:
            while True:
                snap = vision.snapshot()
                rgb = snap["rgb"]
                if send_video and isinstance(rgb, EncodedView) and rgb.sequence != last_rgb_seq:
                    await websocket.send_json(_view_message("video", rgb))
                    last_rgb_seq = rgb.sequence
                map_view = snap["map"]
                now = monotonic()
                if send_map and isinstance(map_view, EncodedView) and map_view.sequence != last_map_seq and now - last_map_sent_s >= map_period_s:
                    await websocket.send_json(
                        {
                            **_view_message("map", map_view),
                            "projection": snap["projection"],
                        }
                    )
                    last_map_seq = map_view.sequence
                    last_map_sent_s = now
                if now - last_telemetry_sent_s >= telemetry_period_s:
                    vslam_status = live_vslam.status()
                    pose_status = live_pose.status()
                    ros_status = ros_pose_bridge.status()
                    await websocket.send_json(
                        {
                            "type": "telemetry",
                            "vision": snap["status"],
                            "imu": snap["imu"],
                            "drive": drive.status(),
                            "pose": pose_status,
                            "survey": survey_recorder.status(),
                            "navigation": navigation.status(),
                            "navigation_preflight": navigation.preflight_status(),
                            "robot_stack": robot_stack.status(),
                            "service_robot": service_robot.status(),
                            "live_isaac_vslam": vslam_status,
                            "vslam_diagnostics": build_vslam_diagnostics(
                                vslam=vslam_status,
                                pose=pose_status,
                                ros_pose_bridge=ros_status,
                                vision=snap,
                            ),
                        }
                    )
                    last_telemetry_sent_s = now
                await asyncio.sleep(min_period_s)
        except WebSocketDisconnect:
            return

    return app


def load_canonical_map(canonical_dir: Path) -> dict[str, Any]:
    if canonical_dir.suffix.lower() in {".yaml", ".yml"}:
        try:
            metadata = load_ros_static_map_metadata(canonical_dir)
        except Exception:
            return {"available": False}
        return {
            "available": True,
            "metadata": {key: value for key, value in metadata.items() if not key.startswith("_")},
            "image_url": "/api/canonical-map/image",
        }

    metadata_path = canonical_dir / "map.json"
    if not metadata_path.exists():
        return {"available": False}
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    return {
        "available": True,
        "metadata": metadata,
        "image_url": "/api/canonical-map/image",
    }


def _read_json_if_exists(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def _live_pose_path(canonical_dir: Path) -> Path:
    if canonical_dir.suffix.lower() in {".yaml", ".yml"}:
        return canonical_dir.with_name(f"{canonical_dir.stem}.live_pose.json")
    return canonical_dir / "live_pose.json"


def _restore_live_pose(live_pose: LiveMapPose, canonical_dir: Path) -> None:
    payload = _read_json_if_exists(_live_pose_path(canonical_dir))
    if not payload.get("available"):
        return
    try:
        live_pose.set_pose(
            float(payload["x_m"]),
            float(payload["y_m"]),
            float(payload.get("yaw_rad", 0.0)),
            source=str(payload.get("source", "manual_estimate")),
        )
    except (KeyError, TypeError, ValueError):
        LOGGER.warning("Ignoring invalid persisted live pose at %s", _live_pose_path(canonical_dir))


def _save_live_pose(canonical_dir: Path, status: dict[str, Any]) -> None:
    if not status.get("available"):
        return
    pose_path = _live_pose_path(canonical_dir)
    pose_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "format": "sn15_live_map_pose_v1",
        "available": True,
        "source": status.get("source", "manual_estimate"),
        "frame": status.get("frame", "map"),
        "x_m": status.get("x_m"),
        "y_m": status.get("y_m"),
        "yaw_rad": status.get("yaw_rad", 0.0),
        "updated_wall_time_s": time(),
    }
    pose_path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _normalize_angle(angle_rad: float) -> float:
    while angle_rad > math.pi:
        angle_rad -= 2.0 * math.pi
    while angle_rad < -math.pi:
        angle_rad += 2.0 * math.pi
    return angle_rad


def static_maneuver_report(
    grid: OccupancyGrid,
    *,
    projection: dict[str, Any] | None,
    pose: dict[str, Any] | None = None,
    vslam: dict[str, Any] | None = None,
    config: StaticManeuverConfig = StaticManeuverConfig(),
) -> dict[str, Any]:
    half_width_m = config.robot_width_m / 2.0
    front_m = config.camera_to_front_m
    rear_m = -(config.robot_length_m - config.camera_to_front_m)
    left_m = -(half_width_m + config.camera_offset_right_m)
    right_m = half_width_m - config.camera_offset_right_m
    forward_left_m = left_m - config.safety_margin_m
    forward_right_m = right_m + config.safety_margin_m
    turn_radius_m = max(
        math.hypot(front_m, left_m),
        math.hypot(front_m, right_m),
        math.hypot(rear_m, left_m),
        math.hypot(rear_m, right_m),
    ) + config.safety_margin_m
    occupied_points = _occupied_local_points(grid)
    forward_obstacles = [
        point
        for point in occupied_points
        if rear_m - config.safety_margin_m <= point["forward_m"] <= front_m + config.forward_lookahead_m + config.safety_margin_m
        and forward_left_m <= point["lateral_m"] <= forward_right_m
    ]
    turn_obstacles = [
        point
        for point in occupied_points
        if math.hypot(point["forward_m"], point["lateral_m"]) <= turn_radius_m
    ]
    left_obstacles = [
        point
        for point in occupied_points
        if rear_m - config.safety_margin_m <= point["forward_m"] <= front_m + config.forward_lookahead_m + config.safety_margin_m
        and 0.0 <= point["lateral_m"] <= turn_radius_m
    ]
    right_obstacles = [
        point
        for point in occupied_points
        if rear_m - config.safety_margin_m <= point["forward_m"] <= front_m + config.forward_lookahead_m + config.safety_margin_m
        and -turn_radius_m <= point["lateral_m"] <= 0.0
    ]
    forward_clear = not forward_obstacles
    turn_in_place_clear = not turn_obstacles
    left_pivot_clear = not left_obstacles
    right_pivot_clear = not right_obstacles
    safe_options = []
    if forward_clear:
        safe_options.append("forward")
    if turn_in_place_clear:
        safe_options.append("turn_in_place")
    if left_pivot_clear:
        safe_options.append("left_pivot")
    if right_pivot_clear:
        safe_options.append("right_pivot")
    issues = []
    if not forward_clear:
        issues.append("forward footprint corridor is blocked")
    if not turn_in_place_clear:
        issues.append("in-place turn swept footprint is blocked")
    if not left_pivot_clear:
        issues.append("left pivot swept area is blocked")
    if not right_pivot_clear:
        issues.append("right pivot swept area is blocked")
    if vslam:
        stereo_rate = float(vslam.get("stereo_rate_hz") or 0.0)
        max_gap = float(vslam.get("max_recent_stereo_interval_s") or 0.0)
        if stereo_rate < NavigationMissionManager.MIN_STEREO_RATE_HZ:
            issues.append(f"VSLAM stereo rate is too low for autonomous maneuver validation: {stereo_rate:.2f} Hz")
        if max_gap > NavigationMissionManager.MAX_STEREO_GAP_S:
            issues.append(f"VSLAM stereo stream has recent {max_gap:.2f} s gap")
    if pose and pose.get("stale"):
        issues.append("live pose is stale")
    return {
        "format": "sn15_static_maneuver_report_v1",
        "ready": bool(safe_options) and not issues,
        "movement_commanded": False,
        "coordinate_frame": "robot_local_depth_grid",
        "footprint": {
            "robot_width_m": config.robot_width_m,
            "robot_length_m": config.robot_length_m,
            "camera_offset_right_m": config.camera_offset_right_m,
            "camera_to_front_m": config.camera_to_front_m,
            "safety_margin_m": config.safety_margin_m,
            "relative_to_camera_m": {
                "front": round(front_m, 3),
                "rear": round(rear_m, 3),
                "left": round(left_m, 3),
                "right": round(right_m, 3),
            },
            "forward_corridor_left_m": round(forward_left_m, 3),
            "forward_corridor_right_m": round(forward_right_m, 3),
            "turn_swept_radius_m": round(turn_radius_m, 3),
            "source": "measured chassis dimensions provided by operator",
        },
        "perception": {
            "nearest_obstacle_m": None if not projection else projection.get("nearest_obstacle_m"),
            "occupied_cells": None if not projection else projection.get("occupied_cells"),
            "valid_depth_pixels": None if not projection else projection.get("valid_depth_pixels"),
        },
        "checks": {
            "forward_clear": forward_clear,
            "turn_in_place_clear": turn_in_place_clear,
            "left_pivot_clear": left_pivot_clear,
            "right_pivot_clear": right_pivot_clear,
            "nearest_forward_block_m": _nearest_distance(forward_obstacles),
            "nearest_turn_block_m": _nearest_distance(turn_obstacles),
            "nearest_left_block_m": _nearest_distance(left_obstacles),
            "nearest_right_block_m": _nearest_distance(right_obstacles),
        },
        "safe_options": safe_options,
        "issues": issues,
        "recommendation": "do not move autonomously" if issues else "static local grid has at least one clear maneuver option",
    }


def _occupied_local_points(grid: OccupancyGrid) -> list[dict[str, float]]:
    points: list[dict[str, float]] = []
    for row in range(grid.height):
        for col in range(grid.width):
            cell = GridCell(row=row, col=col)
            if grid.get(cell) >= OCCUPIED:
                center = grid.cell_center(cell)
                points.append({"forward_m": center.x, "lateral_m": center.y})
    return points


def _nearest_distance(points: list[dict[str, float]]) -> float | None:
    if not points:
        return None
    return round(min(math.hypot(point["forward_m"], point["lateral_m"]) for point in points), 3)


def build_vslam_diagnostics(
    *,
    vslam: dict[str, Any],
    pose: dict[str, Any],
    ros_pose_bridge: dict[str, Any],
    vision: dict[str, Any],
    config: VslamReadinessConfig = VslamReadinessConfig(),
) -> dict[str, Any]:
    failures: list[str] = []
    log = vslam.get("log_diagnostics") if isinstance(vslam, dict) else {}
    log = log if isinstance(log, dict) else {}
    pose_rate_hz = float(pose.get("observation_rate_hz") or 0.0)
    pose_age_raw = pose.get("age_s")
    pose_age_s = float(pose_age_raw) if pose_age_raw is not None else None
    jump_m = float(pose.get("last_observation_delta_m") or 0.0)
    yaw_jump_rad = float(pose.get("last_observation_yaw_delta_rad") or 0.0)
    stereo_rate_hz = float(vslam.get("stereo_rate_hz") or 0.0)
    stereo_age_s = vslam.get("stereo_age_s")
    stereo_age_value = float(stereo_age_s) if stereo_age_s is not None else 999.0
    recent_tracking_errors = int(log.get("tracking_lost_warnings") or 0) + int(log.get("failed_track_errors") or 0) + int(log.get("pnp_failures") or 0)

    if int(log.get("dimension_mismatch_errors") or 0) > 0:
        failures.append("Isaac ROS reports image/camera_info dimension mismatch")
    if not pose.get("available") or pose.get("stale"):
        failures.append("Isaac ROS map-frame pose is unavailable or stale")
    if pose.get("source") not in LiveMapPose.LOCALIZED_SOURCES:
        failures.append("pose source is not Isaac ROS localization")
    if pose_rate_hz < config.min_pose_rate_hz:
        failures.append(f"Isaac ROS pose update rate is too low: {pose_rate_hz:.2f} Hz")
    if pose_age_s is not None and pose_age_s > config.max_pose_age_s:
        failures.append(f"Isaac ROS pose age is too high: {pose_age_s:.2f} s")
    if jump_m > config.max_pose_jump_m:
        failures.append(f"Isaac ROS pose jumped {jump_m:.2f} m")
    if yaw_jump_rad > config.max_yaw_jump_rad:
        failures.append(f"Isaac ROS yaw jumped {yaw_jump_rad:.2f} rad")
    if recent_tracking_errors > config.max_recent_tracking_errors and pose_rate_hz < max(4.0, config.min_pose_rate_hz):
        failures.append(f"Isaac ROS tracking log has {recent_tracking_errors} recent warnings/errors and weak pose rate")
    vision_status = vision.get("status", {}) if isinstance(vision, dict) else {}
    if not isinstance(vision_status, dict) or not vision_status.get("running"):
        failures.append("OAK-D stream is not running")
    if stereo_age_s is None:
        failures.append("synchronized stereo has not published yet")
    elif stereo_age_value > config.hard_max_stereo_age_s:
        failures.append(f"synchronized stereo is hard-stale: {stereo_age_value:.2f} s")
    elif stereo_age_value > config.max_stereo_age_s and (pose_age_s is None or pose_age_s > config.max_pose_age_s or stereo_rate_hz < config.min_stereo_rate_hz):
        failures.append(f"synchronized stereo is stale: {stereo_age_value:.2f} s")
    if stereo_rate_hz < config.min_stereo_rate_hz:
        failures.append(f"synchronized stereo rate is too low: {stereo_rate_hz:.2f} Hz")

    return {
        "ready": not failures,
        "gate_failures": _dedupe_strings(failures),
        "metrics": {
            "stereo_rate_hz": round(stereo_rate_hz, 2),
            "stereo_age_s": round(stereo_age_value, 3) if stereo_age_s is not None else None,
            "stereo_hard_max_age_s": round(config.hard_max_stereo_age_s, 3),
            "pose_rate_hz": round(pose_rate_hz, 2),
            "pose_age_s": round(pose_age_s, 3) if pose_age_s is not None else None,
            "pose_jump_m": round(jump_m, 4),
            "yaw_jump_rad": round(yaw_jump_rad, 4),
            "recent_tracking_errors": recent_tracking_errors,
            "odometry_anchor": ros_pose_bridge.get("odometry_anchor") if isinstance(ros_pose_bridge, dict) else None,
        },
        "log_diagnostics": log,
        "validation_procedure": [
            "stationary: pose age must remain fresh and pose jump must stay below limits while the robot is not moving",
            "1m measured motion: after slow teleop forward exactly 1m, measured map displacement should be within 5cm and yaw error below 15deg",
            "loop: after a closed loop, return near the start marker and verify map-frame pose is nearly coincident before enabling autonomous round trip",
        ],
    }


def _dedupe_strings(items: list[str]) -> list[str]:
    seen: set[str] = set()
    output: list[str] = []
    for item in items:
        if item in seen:
            continue
        seen.add(item)
        output.append(item)
    return output


def _topic_info_subscription_count(stdout: str) -> int:
    for line in stdout.splitlines():
        clean = line.strip()
        if not clean.lower().startswith("subscription count:"):
            continue
        try:
            return int(clean.split(":", 1)[1].strip())
        except ValueError:
            return 0
    return 0


class RobotStackManager:
    def __init__(
        self,
        *,
        root_dir: Path,
        launch_script: Path | None = None,
        command_runner: Any | None = None,
        process_starter: Any | None = None,
        process_killer: Any | None = None,
        process_group_getter: Any | None = None,
        sleep_fn: Callable[[float], Any] | None = None,
    ) -> None:
        self.root_dir = root_dir
        self.launch_script = launch_script or root_dir / "scripts" / "launch_service_robot_stack"
        self._command_runner = command_runner or subprocess.run
        self._process_starter = process_starter or subprocess.Popen
        self._process_killer = process_killer or os.killpg
        self._process_group_getter = process_group_getter or os.getpgid
        self._sleep_fn = sleep_fn or sleep
        self._lock = threading.RLock()
        self._process: subprocess.Popen[Any] | None = None
        self._status: dict[str, Any] = {
            "state": "idle",
            "message": "robot stack has not been launched from the dashboard",
            "log_path": "",
            "failure_summary": "",
            "updated_s": time(),
        }

    def status(self, *, check_graph: bool = False) -> dict[str, Any]:
        with self._lock:
            status = dict(self._status)
            process = self._process
            log_path = str(status.get("log_path", "") or "")
        if process is not None and process.poll() is None and status.get("state") != "running":
            status["state"] = "starting"
        elif process is not None and process.poll() not in (None, 0) and status.get("state") == "starting":
            failure_summary = self._summarize_launch_failure(log_path)
            status["state"] = "error"
            status["failure_summary"] = failure_summary
            status["message"] = failure_summary or f"robot stack launcher exited with {process.returncode}"
            with self._lock:
                self._status = {**status, "updated_s": time()}
        if check_graph and (process is not None or status.get("state") not in {"idle", "error"}):
            status.update(self._graph_status())
            status["launch_process_running"] = self._launch_process_running()
            if status.get("patrol_topic_available"):
                status["state"] = "running"
                status["message"] = "robot navigation stack is running"
                with self._lock:
                    self._status = {**status, "updated_s": time()}
            elif status["launch_process_running"]:
                status["state"] = "running"
                status["message"] = "robot stack launch process is already running"
                with self._lock:
                    self._status = {**status, "updated_s": time()}
            elif status.get("state") in {"idle", "starting"}:
                latest_log_path = self._last_log_path()
                failure_summary = self._summarize_launch_failure(latest_log_path)
                if failure_summary:
                    status["state"] = "error"
                    status["message"] = failure_summary
                    status["failure_summary"] = failure_summary
                    status["log_path"] = latest_log_path
                    with self._lock:
                        self._status = {**status, "updated_s": time()}
            elif status.get("state") == "running":
                status["state"] = "idle"
                status["message"] = "robot navigation stack is not running"
                with self._lock:
                    self._status = {**status, "updated_s": time()}
        elif check_graph:
            status["launch_process_running"] = self._launch_process_running()
            node_status = self._stack_node_status()
            status.update(node_status)
            if status["launch_process_running"]:
                status.update(self._graph_status())
                status["state"] = "running"
                status["message"] = "robot stack launch process is already running"
                with self._lock:
                    self._status = {**status, "updated_s": time()}
            elif node_status.get("stack_nodes_available"):
                status["patrol_topic_available"] = bool(node_status.get("patrol_mission_node_available"))
                status["state"] = "running"
                status["message"] = "robot navigation stack is already running"
                with self._lock:
                    self._status = {**status, "updated_s": time()}
            else:
                status["patrol_topic_available"] = False
                status["graph_message"] = "robot stack has not been launched from this dashboard"
        return status

    def start(self) -> dict[str, Any]:
        graph = self._graph_status()
        if graph.get("patrol_topic_available"):
            return self._set_status("running", "robot navigation stack is already running", "", extra=graph)
        if self._launch_process_running():
            return self._set_status(
                "running",
                "robot stack launch process is already running; not starting a duplicate",
                "",
                extra={**graph, "launch_process_running": True},
            )
        with self._lock:
            if self._process is not None and self._process.poll() is None:
                return {**self._status, **graph, "state": "starting", "message": "robot stack launch is already in progress"}
            if self._process is not None and self._process.poll() not in (None, 0):
                failure_summary = self._summarize_launch_failure(str(self._status.get("log_path", "") or ""))
                self._status = {
                    **self._status,
                    "state": "error",
                    "message": failure_summary or f"robot stack launcher exited with {self._process.returncode}",
                    "failure_summary": failure_summary,
                    "updated_s": time(),
                }
            if not self.launch_script.exists():
                return self._set_status("error", f"launch script not found: {self.launch_script}", "", extra=graph)
            log_dir = self.root_dir / "data" / "runs" / "ros_logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            log_path = log_dir / f"service_robot_stack_{int(time())}.log"
            env = os.environ.copy()
            env.setdefault("SN15_ROS_DISTRO", "jazzy")
            env.setdefault("DISPLAY", ":1")
            env.setdefault("XDG_RUNTIME_DIR", "/run/user/1000")
            env.setdefault("XAUTHORITY", "/run/user/1000/gdm/Xauthority")
            try:
                log_file = log_path.open("ab")
                try:
                    self._process = self._process_starter(
                        [str(self.launch_script)],
                        cwd=str(self.root_dir),
                        env=env,
                        stdout=log_file,
                        stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                finally:
                    log_file.close()
            except Exception as exc:
                LOGGER.exception("failed to start robot stack")
                return self._set_status("error", str(exc), str(log_path), extra=graph)
            return self._set_status("starting", "robot stack launch started; RViz should open from this command", str(log_path), extra=graph)

    def kill(self) -> dict[str, Any]:
        pids = self._running_stack_pids()
        killed_groups, errors = self._kill_process_groups(pids, signal.SIGTERM)
        forced_groups: list[int] = []
        if killed_groups:
            self._sleep_fn(0.8)
            remaining_pids = self._running_stack_pids()
            forced_groups, force_errors = self._kill_process_groups(remaining_pids, signal.SIGKILL)
            errors.extend(force_errors)

        if killed_groups or forced_groups:
            with self._lock:
                self._process = None
            message = f"kill signal sent to robot stack process group(s): {', '.join(str(pgid) for pgid in killed_groups)}"
            if forced_groups:
                message += f"; forced remaining group(s): {', '.join(str(pgid) for pgid in forced_groups)}"
            return self._set_status(
                "idle",
                message,
                "",
                extra={"killed_process_groups": killed_groups, "forced_process_groups": forced_groups, "errors": errors},
            )
        if errors:
            return self._set_status("error", f"failed to kill robot stack: {'; '.join(errors)}", self._last_log_path(), extra={"errors": errors})
        with self._lock:
            if self._process is not None and self._process.poll() is not None:
                self._process = None
        return self._set_status("idle", "robot stack is not running", "", extra={"killed_process_groups": [], "forced_process_groups": []})

    def _running_stack_pids(self) -> set[int]:
        pids: set[int] = set()
        with self._lock:
            process = self._process
        if process is not None and process.poll() is None:
            pids.add(int(process.pid))
        pids.update(self._launch_process_pids())
        pids.update(self._stack_process_pids())
        return pids

    def _kill_process_groups(self, pids: set[int], sig: int) -> tuple[list[int], list[str]]:
        killed_groups: list[int] = []
        errors: list[str] = []
        own_pgid = int(os.getpgid(os.getpid()))
        for pid in sorted(pids):
            try:
                pgid = int(self._process_group_getter(pid))
                if pgid == own_pgid:
                    continue
                if pgid in killed_groups:
                    continue
                self._process_killer(pgid, sig)
                killed_groups.append(pgid)
            except ProcessLookupError:
                continue
            except Exception as exc:
                errors.append(f"{pid}: {exc}")
        return killed_groups, errors

    def _graph_status(self) -> dict[str, Any]:
        topic = "/sn15_patrol_mission/go_to"
        return self._topic_subscription_status(topic, key="patrol_topic_available", ready_message="patrol command topic has a subscriber")

    def _topic_subscription_status(self, topic: str, *, key: str, ready_message: str) -> dict[str, Any]:
        last_message = ""
        for attempt in range(3):
            try:
                result = self._command_runner(
                    ["ros2", "topic", "info", topic, "--verbose"],
                    capture_output=True,
                    text=True,
                    timeout=5.0,
                )
            except Exception as exc:
                last_message = str(exc)
            else:
                stdout = str(getattr(result, "stdout", "") or "")
                stderr = str(getattr(result, "stderr", "") or "")
                if int(getattr(result, "returncode", 1)) == 0 and _topic_info_subscription_count(stdout) > 0:
                    return {key: True, "graph_message": ready_message}
                last_message = stderr.strip() or stdout.strip() or "patrol command topic has no subscriber"
            if attempt < 2:
                sleep(0.25)
        return {key: False, "graph_message": last_message}

    def _launch_process_running(self) -> bool:
        return bool(self._launch_process_pids())

    def _launch_process_pids(self) -> list[int]:
        try:
            result = self._command_runner(["pgrep", "-f", "sn15_vision_nav.launch.py"], capture_output=True, text=True, timeout=3.0)
        except Exception:
            return []
        if int(getattr(result, "returncode", 1)) != 0:
            return []
        pids: list[int] = []
        for line in str(getattr(result, "stdout", "") or "").splitlines():
            try:
                pids.append(int(line.strip()))
            except ValueError:
                continue
        return pids

    def _stack_process_pids(self) -> list[int]:
        patterns = (
            "ros2 launch sn15_bringup sn15_vision_nav.launch.py",
            "sn15_drive_bridge",
            "controller_server",
            "planner_server",
            "bt_navigator",
            "collision_monitor",
            "sn15_patrol_mission",
            "sn15_cmd_vel_mux",
            "sn15_safety_gate",
            "sn15_obstacle_stop_logger",
            "sn15_blocked_forward_recovery",
            "sn15_navigation_supervisor",
            "sn15_manual_teleop",
            "sn15_manual_teleop_relay",
            "sn15_vslam_gate",
            "sn15_oak_usb_monitor",
            "sn15_localization_scan_selector",
            "sn15_robot_footprint_marker",
            "sn15_amcl_jump_guard",
            "sn15_lifecycle_active_guard",
            "sn15_ultrasonic_serial_bridge",
            "rplidar_composition",
            "component_container",
            "component_container_mt",
            "map_server",
            "amcl",
            "lifecycle_manager",
            "velocity_smoother",
            "waypoint_follower",
            "smoother_server",
            "route_server",
            "behavior_server",
            "docking_server",
            "static_transform_publisher",
        )
        pids: set[int] = set()
        own_pid = os.getpid()
        own_pgid = int(os.getpgid(own_pid))
        for pattern in patterns:
            try:
                result = self._command_runner(["pgrep", "-f", pattern], capture_output=True, text=True, timeout=3.0)
            except Exception:
                continue
            if int(getattr(result, "returncode", 1)) != 0:
                continue
            for line in str(getattr(result, "stdout", "") or "").splitlines():
                try:
                    pid = int(line.strip())
                except ValueError:
                    continue
                if pid == own_pid:
                    continue
                try:
                    if int(self._process_group_getter(pid)) == own_pgid:
                        continue
                except Exception:
                    continue
                pids.add(pid)
        return sorted(pids)

    def _stack_node_status(self) -> dict[str, Any]:
        expected_nodes = {
            "/sn15_patrol_mission",
            "/sn15_drive_bridge",
            "/controller_server",
            "/planner_server",
            "/bt_navigator",
        }
        try:
            result = self._command_runner(["ros2", "node", "list"], capture_output=True, text=True, timeout=4.0)
        except Exception as exc:
            return {
                "stack_nodes_available": False,
                "patrol_mission_node_available": False,
                "graph_message": str(exc),
            }
        stdout = str(getattr(result, "stdout", "") or "")
        stderr = str(getattr(result, "stderr", "") or "").strip()
        if int(getattr(result, "returncode", 1)) != 0:
            return {
                "stack_nodes_available": False,
                "patrol_mission_node_available": False,
                "graph_message": stderr or stdout.strip() or f"ros2 node list exited with {result.returncode}",
            }
        nodes = {line.strip() for line in stdout.splitlines() if line.strip()}
        present = sorted(expected_nodes.intersection(nodes))
        return {
            "stack_nodes_available": bool(present),
            "patrol_mission_node_available": "/sn15_patrol_mission" in nodes,
            "graph_message": f"stack nodes visible: {', '.join(present)}" if present else "robot stack nodes are not visible",
        }

    def _last_log_path(self) -> str:
        with self._lock:
            log_path = str(self._status.get("log_path", "") or "")
        if log_path:
            return log_path
        log_dir = self.root_dir / "data" / "runs" / "ros_logs"
        try:
            latest = max(log_dir.glob("service_robot_stack_*.log"), key=lambda path: path.stat().st_mtime)
        except (OSError, ValueError):
            return ""
        return str(latest)

    def _summarize_launch_failure(self, log_path: str) -> str:
        if not log_path:
            return ""
        path = Path(log_path)
        if not path.exists():
            return ""
        try:
            lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError:
            return ""
        for line in reversed(lines[-240:]):
            clean = line.strip()
            if "No Canalyst-II USB device found" in clean:
                return "Robot stack failed: CANalyst-II USB adapter is not detected. Check the adapter USB cable/power, then start the stack again."
            if "did not receive motor controller feedback" in clean:
                return f"Robot stack failed: {clean}. Check motor driver power/enable, CAN-H/CAN-L wiring, termination, bitrate, and motor CAN ID."
        for line in reversed(lines[-240:]):
            clean = line.strip()
            if not clean:
                continue
            if "sn15_drive_bridge startup/runtime failed" in clean:
                return f"Robot stack failed: {clean}"
            if "process has died" in clean and "sn15_drive_bridge" in clean:
                return "Robot stack failed: drive bridge process exited. Check the launch log for the hardware error."
            if "[ERROR]" in clean and "process has died" in clean:
                return f"Robot stack failed: {clean}"
        return ""

    def _set_status(self, state: str, message: str, log_path: str, *, extra: dict[str, Any] | None = None) -> dict[str, Any]:
        with self._lock:
            self._status = {
                "state": state,
                "message": message,
                "log_path": log_path,
                "failure_summary": "",
                "updated_s": time(),
            }
            return {**self._status, **(extra or {})}


class PatrolPointsManager:
    TABLE_NAMES = tuple(f"t{index}" for index in range(1, 11))
    REQUIRED_NAMES = ("kitchen", "counter")

    def __init__(
        self,
        *,
        root_dir: Path,
        points_path: Path | None = None,
        command_runner: Any | None = None,
    ) -> None:
        self.root_dir = root_dir
        self.points_path = points_path or root_dir / "ros2_ws" / "src" / "sn15_patrol" / "patrol_points" / "service_points.txt"
        self.installed_points_path = (
            root_dir / "ros2_ws" / "install" / "sn15_patrol" / "share" / "sn15_patrol" / "patrol_points" / "service_points.txt"
        )
        self._command_runner = command_runner or subprocess.run

    def load(self) -> dict[str, Any]:
        metadata: dict[str, str] = {
            "frame_id": "map",
            "loop": "false",
            "mode": "table_counter",
            "home": "kitchen",
            "counter": "counter",
        }
        points: dict[str, dict[str, Any]] = {}
        if self.points_path.exists():
            for line in self.points_path.read_text(encoding="utf-8").splitlines():
                clean = line.split("#", 1)[0].strip()
                if not clean:
                    continue
                if "=" in clean:
                    key, value = clean.split("=", 1)
                    metadata[key.strip()] = value.strip()
                    continue
                tokens = clean.split()
                if len(tokens) not in (3, 4):
                    continue
                name = self._normalize_point_name(tokens[0])
                if name is None:
                    continue
                points[name] = {
                    "name": name,
                    "x_m": float(tokens[1]),
                    "y_m": float(tokens[2]),
                    "yaw_rad": float(tokens[3]) if len(tokens) == 4 else 0.0,
                    "enabled": True,
                }
        return {
            "path": str(self.points_path),
            "frame_id": metadata.get("frame_id", "map"),
            "loop": metadata.get("loop", "false").lower() == "true",
            "mode": metadata.get("mode", "table_counter"),
            "home": metadata.get("home", "kitchen"),
            "counter": metadata.get("counter", "counter"),
            "points": self._ordered_points(points),
        }

    def enabled_table_names(self) -> tuple[str, ...]:
        points = self.load().get("points", [])
        enabled: list[str] = []
        for point in points:
            if not isinstance(point, dict):
                continue
            name = str(point.get("name", ""))
            if name in self.TABLE_NAMES and bool(point.get("enabled")):
                enabled.append(name)
        return tuple(enabled)

    def save(self, payload: dict[str, Any]) -> dict[str, Any]:
        raw_points = payload.get("points")
        if not isinstance(raw_points, list):
            raise ValueError("points must be a list")
        points: dict[str, dict[str, Any]] = {}
        for raw_point in raw_points:
            if not isinstance(raw_point, dict):
                raise ValueError("each point must be an object")
            name = self._normalize_point_name(str(raw_point.get("name", "")))
            if name is None:
                raise ValueError(f"unsupported point name: {raw_point.get('name', '')}")
            enabled = bool(raw_point.get("enabled", name in self.REQUIRED_NAMES))
            if name in self.REQUIRED_NAMES:
                enabled = True
            if not enabled:
                points[name] = {"name": name, "enabled": False}
                continue
            points[name] = {
                "name": name,
                "x_m": self._number(raw_point, "x_m", "x"),
                "y_m": self._number(raw_point, "y_m", "y"),
                "yaw_rad": self._number(raw_point, "yaw_rad", "yaw", default=0.0),
                "enabled": True,
            }

        for name in self.REQUIRED_NAMES:
            if not points.get(name, {}).get("enabled"):
                raise ValueError(f"{name} point is required")
        enabled_tables = [index for index, name in enumerate(self.TABLE_NAMES, start=1) if points.get(name, {}).get("enabled")]
        if not enabled_tables:
            raise ValueError("at least t1 is required")
        missing = [index for index in range(1, max(enabled_tables) + 1) if index not in enabled_tables]
        if missing:
            names = ", ".join(f"t{index}" for index in missing)
            raise ValueError(f"table points must be contiguous from t1; missing: {names}")

        text = self._format_points_file(points)
        saved_paths: list[str] = []
        for path in self._save_paths():
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")
            saved_paths.append(str(path))
        return {"saved": True, "paths": saved_paths, **self.load()}

    def reload(self) -> dict[str, Any]:
        try:
            result = self._command_runner(
                ["ros2", "service", "call", "/sn15_patrol_mission/reload", "std_srvs/srv/Trigger", "{}"],
                capture_output=True,
                text=True,
                timeout=10.0,
            )
        except FileNotFoundError:
            return {"state": "error", "message": "ros2 command was not found; start the web server from a sourced ROS environment"}
        except subprocess.TimeoutExpired:
            return {"state": "error", "message": "timed out calling patrol reload service"}
        stdout = str(getattr(result, "stdout", "") or "").strip()
        stderr = str(getattr(result, "stderr", "") or "").strip()
        if int(getattr(result, "returncode", 1)) != 0:
            return {"state": "error", "message": stderr or stdout or f"reload exited with {result.returncode}"}
        return {"state": "active", "message": stdout or "patrol points reload requested"}

    def _ordered_points(self, points: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
        ordered: list[dict[str, Any]] = []
        for name in (*self.REQUIRED_NAMES, *self.TABLE_NAMES):
            point = dict(points.get(name, {"name": name, "enabled": name in self.REQUIRED_NAMES}))
            point.setdefault("x_m", None)
            point.setdefault("y_m", None)
            point.setdefault("yaw_rad", 0.0)
            point.setdefault("enabled", name in self.REQUIRED_NAMES)
            ordered.append(point)
        return ordered

    def _format_points_file(self, points: dict[str, dict[str, Any]]) -> str:
        lines = [
            "# Service-bot named points.",
            "# Update these from the web interface or RViz.",
            "# Tables use contiguous names t1, t2, ... t10.",
            "",
            "frame_id=map",
            "loop=false",
            "mode=table_counter",
            "home=kitchen",
            "counter=counter",
            "",
        ]
        for name in ("kitchen", *self.TABLE_NAMES, "counter"):
            point = points.get(name)
            if not point or not point.get("enabled"):
                continue
            lines.append(f"{name} {point['x_m']:.3f} {point['y_m']:.3f} {point['yaw_rad']:.6f}")
        return "\n".join(lines) + "\n"

    def _save_paths(self) -> tuple[Path, ...]:
        if self.installed_points_path.exists() and self.installed_points_path != self.points_path:
            return (self.points_path, self.installed_points_path)
        return (self.points_path,)

    def _normalize_point_name(self, name: str) -> str | None:
        normalized = name.strip().lower().replace(" ", "")
        if normalized in self.REQUIRED_NAMES:
            return normalized
        if normalized == "table":
            return "t1"
        if normalized.startswith("table") and normalized.removeprefix("table").isdigit():
            index = int(normalized.removeprefix("table"))
            return f"t{index}" if 1 <= index <= len(self.TABLE_NAMES) else None
        if normalized.startswith("t") and normalized.removeprefix("t").isdigit():
            index = int(normalized.removeprefix("t"))
            return normalized if 1 <= index <= len(self.TABLE_NAMES) else None
        return None

    def _number(self, raw_point: dict[str, Any], primary: str, alias: str, *, default: float | None = None) -> float:
        value = raw_point.get(primary, raw_point.get(alias, default))
        if value is None or value == "":
            if default is not None:
                return default
            raise ValueError(f"{raw_point.get('name', 'point')} needs {primary}")
        number = float(value)
        if not math.isfinite(number):
            raise ValueError(f"{raw_point.get('name', 'point')} {primary} must be finite")
        return number


class PatrolServiceManager:
    VALID_SERVICE_MODES = {"mode1", "mode2", "mode3", "mode4"}
    VALID_DIRECT_TARGETS = {"patrol", "stop", "kitchen", "counter", "table", "t1"}
    MAX_TABLES = 10

    def __init__(
        self,
        *,
        topic: str = "/sn15_patrol_mission/go_to",
        state_topic: str = "/sn15_patrol_mission/state",
        message_type: str = "std_msgs/msg/String",
        command_runner: Any | None = None,
        enabled_tables_provider: Callable[[], tuple[str, ...] | list[str] | set[str]] | None = None,
    ) -> None:
        self.topic = topic
        self.state_topic = state_topic
        self.message_type = message_type
        self._command_runner = command_runner or subprocess.run
        self._enabled_tables_provider = enabled_tables_provider
        self._lock = threading.Lock()
        self._status: dict[str, Any] = {
            "state": "idle",
            "message": "service robot bridge is ready",
            "topic": self.topic,
            "last_command": "",
            "last_flow": "",
            "updated_s": time(),
        }

    def status(self, *, check_graph: bool = False) -> dict[str, Any]:
        with self._lock:
            status = dict(self._status)
        if check_graph:
            graph = self._topic_graph_status()
            status.update(graph)
            graph_message = str(graph.get("graph_message", "") or "")
            if graph.get("topic_available") or self.state_topic in graph_message:
                mission_status = self._latest_mission_state()
                status.update(mission_status)
                self._reconcile_status_with_mission(status, mission_status)
        return status

    def start_patrol(self) -> dict[str, Any]:
        return self.publish("patrol", flow="patrol")

    def stop(self) -> dict[str, Any]:
        return self.publish("stop", flow="stop")

    def go_kitchen(self) -> dict[str, Any]:
        return self.publish("kitchen", flow="service_wait_kitchen")

    def go_counter(self) -> dict[str, Any]:
        return self.publish("counter", flow="service_counter")

    def cancel_service_resume_patrol(self) -> dict[str, Any]:
        stopped = self.publish("stop", flow="cancel_service")
        if stopped.get("state") == "error":
            return stopped
        sleep(0.25)
        return self.publish("patrol", flow="patrol")

    def reset_status(self, message: str = "service robot stack is stopped") -> dict[str, Any]:
        return self._set_status("idle", message, "", "")

    def service_mode(self, mode: str, tables: list[str]) -> dict[str, Any]:
        normalized_mode = mode.strip().lower()
        normalized_tables = self._validate_service_selection(normalized_mode, tables)
        command = f"{normalized_mode}:{','.join(normalized_tables)}"
        return self.publish(command, flow=normalized_mode)

    def publish(self, command: str, *, flow: str) -> dict[str, Any]:
        normalized = self._validate_command(command)
        args = [
            "ros2",
            "topic",
            "pub",
            "--once",
            self.topic,
            self.message_type,
            json.dumps({"data": normalized}),
        ]
        try:
            result = self._command_runner(args, capture_output=True, text=True, timeout=8.0)
        except FileNotFoundError:
            return self._set_status(
                "error",
                "ros2 command was not found; start the web server from a sourced ROS environment",
                normalized,
                flow,
            )
        except subprocess.TimeoutExpired:
            return self._set_status("error", f"timed out publishing {normalized}", normalized, flow)
        except Exception as exc:  # pragma: no cover - integration guard
            LOGGER.exception("service robot command failed")
            return self._set_status("error", str(exc), normalized, flow)

        stdout = str(getattr(result, "stdout", "") or "").strip()
        stderr = str(getattr(result, "stderr", "") or "").strip()
        if int(getattr(result, "returncode", 1)) != 0:
            message = stderr or stdout or f"ros2 topic pub exited with {result.returncode}"
            return self._set_status("error", message, normalized, flow)
        message = stdout.splitlines()[-1] if stdout else f"published {normalized}"
        return self._set_status("active", message, normalized, flow)

    def _topic_graph_status(self) -> dict[str, Any]:
        last_message = ""
        for attempt in range(3):
            try:
                result = self._command_runner(
                    ["ros2", "topic", "info", self.topic, "--verbose"],
                    capture_output=True,
                    text=True,
                    timeout=5.0,
                )
            except Exception as exc:
                last_message = str(exc)
            else:
                stdout = str(getattr(result, "stdout", "") or "")
                stderr = str(getattr(result, "stderr", "") or "")
                if int(getattr(result, "returncode", 1)) == 0 and _topic_info_subscription_count(stdout) > 0:
                    return {"topic_available": True, "graph_message": "topic subscriber is visible"}
                last_message = stderr.strip() or stdout.strip() or "topic subscriber is not visible"
            if attempt < 2:
                sleep(0.25)
        return {"topic_available": False, "graph_message": last_message}

    def _latest_mission_state(self) -> dict[str, Any]:
        try:
            result = self._command_runner(
                ["ros2", "topic", "echo", "--once", self.state_topic, "std_msgs/msg/String", "--field", "data"],
                capture_output=True,
                text=True,
                timeout=4.0,
            )
        except subprocess.TimeoutExpired:
            return {"mission_state_available": False, "mission_state_message": f"timed out waiting for {self.state_topic}"}
        except Exception as exc:
            return {"mission_state_available": False, "mission_state_message": str(exc)}
        stdout = str(getattr(result, "stdout", "") or "")
        stderr = str(getattr(result, "stderr", "") or "").strip()
        if int(getattr(result, "returncode", 1)) != 0:
            return {"mission_state_available": False, "mission_state_message": stderr or stdout.strip() or f"state echo exited with {result.returncode}"}
        for line in stdout.splitlines():
            clean = line.strip().strip("'")
            if not clean.startswith("{"):
                continue
            try:
                return {"mission_state_available": True, "mission_state": json.loads(clean)}
            except json.JSONDecodeError as exc:
                return {"mission_state_available": False, "mission_state_message": f"invalid mission state JSON: {exc}"}
        return {"mission_state_available": False, "mission_state_message": "mission state message was empty"}

    def _reconcile_status_with_mission(self, status: dict[str, Any], mission_status: dict[str, Any]) -> None:
        if not mission_status.get("mission_state_available"):
            return
        mission = mission_status.get("mission_state")
        if not isinstance(mission, dict):
            return
        mission_state = str(mission.get("state") or "")
        mission_active = bool(mission.get("active", mission_state in {"starting", "sending_goal", "accepted", "feedback", "active"}))
        if mission_active:
            return
        if mission_state in {"idle", "finished", "stopped", "canceled", "cancelled", "failed", "rejected"}:
            status["state"] = "idle" if mission_state in {"idle", "finished", "stopped", "canceled", "cancelled"} else mission_state
            detail = mission.get("detail")
            status["message"] = str(detail) if detail else f"mission state: {mission_state}"

    def _set_status(self, state: str, message: str, command: str, flow: str, *, extra: dict[str, Any] | None = None) -> dict[str, Any]:
        with self._lock:
            self._status = {
                "state": state,
                "message": message,
                "topic": self.topic,
                "last_command": command,
                "last_flow": flow,
                "updated_s": time(),
            }
            return {**self._status, **(extra or {})}

    def _validate_command(self, command: str) -> str:
        normalized = command.strip().lower().replace(" ", "")
        if not normalized:
            raise ValueError("service robot command is required")
        if normalized in self.VALID_DIRECT_TARGETS:
            if normalized in {"table", "t1"}:
                return self._validate_table_enabled(self._normalize_table_name(normalized))
            return normalized
        if self._is_table_name(normalized):
            return self._validate_table_enabled(self._normalize_table_name(normalized))
        if ":" in normalized:
            mode, raw_tables = normalized.split(":", 1)
            tables = [item for item in raw_tables.split(",") if item]
            valid_tables = self._validate_service_selection(mode, tables)
            return f"{mode}:{','.join(valid_tables)}"
        raise ValueError(f"unsupported service robot command: {command}")

    def _validate_service_selection(self, mode: str, tables: list[str]) -> list[str]:
        if mode not in self.VALID_SERVICE_MODES:
            raise ValueError(f"unsupported service mode: {mode}")
        normalized = [self._normalize_table_name(item) for item in tables]
        normalized = _dedupe_strings(normalized)
        if not normalized:
            raise ValueError("select at least one table")
        enabled_tables = self._enabled_tables()
        if enabled_tables is not None:
            disabled = [table for table in normalized if table not in enabled_tables]
            if disabled:
                raise ValueError(f"table point is not enabled: {', '.join(disabled)}")
        if mode in {"mode1", "mode3"} and len(normalized) != 1:
            raise ValueError(f"{mode} accepts exactly one table")
        return normalized

    def _validate_table_enabled(self, table: str) -> str:
        enabled_tables = self._enabled_tables()
        if enabled_tables is not None and table not in enabled_tables:
            raise ValueError(f"table point is not enabled: {table}")
        return table

    def _enabled_tables(self) -> set[str] | None:
        if self._enabled_tables_provider is None:
            return None
        return {self._normalize_table_name(table) for table in self._enabled_tables_provider()}

    def _normalize_table_name(self, value: str) -> str:
        table = str(value).strip().lower().replace(" ", "")
        if table == "table":
            return "t1"
        if not self._is_table_name(table):
            raise ValueError(f"invalid table: {value}")
        if table.startswith("table"):
            return f"t{int(table.removeprefix('table'))}"
        return table

    def _is_table_name(self, value: str) -> bool:
        if value.startswith("table"):
            suffix = value.removeprefix("table")
        elif value.startswith("t"):
            suffix = value.removeprefix("t")
        else:
            return False
        return suffix.isdigit() and 1 <= int(suffix) <= self.MAX_TABLES


def _map_point_from_request(payload: dict[str, Any], metadata: dict[str, Any]) -> MapPoint:
    if "x_m" in payload and "y_m" in payload:
        return MapPoint(x_m=float(payload["x_m"]), y_m=float(payload["y_m"]))
    if "pixel_x" in payload and "pixel_y" in payload:
        return pixel_to_world(metadata, float(payload["pixel_x"]), float(payload["pixel_y"]))
    raise MapContractError("point must include x_m/y_m or pixel_x/pixel_y")


def occupancy_grid_to_image(grid: OccupancyGrid, result: DepthProjectionResult | None = None, size_px: int = 520) -> Image.Image:
    rows = grid.rows()
    data = np.zeros((grid.height, grid.width, 3), dtype=np.uint8)
    for row_idx, row in enumerate(rows):
        for col_idx, value in enumerate(row):
            if value >= OCCUPIED:
                data[row_idx, col_idx] = (210, 42, 42)
            elif value == UNKNOWN:
                data[row_idx, col_idx] = (128, 128, 128)
            elif value == FREE:
                data[row_idx, col_idx] = (235, 239, 241)
            else:
                data[row_idx, col_idx] = (210, 217, 221)
    image = Image.fromarray(np.flipud(data), mode="RGB").resize((size_px, size_px), Image.Resampling.NEAREST)
    draw = ImageDraw.Draw(image)
    center = size_px // 2
    draw.polygon([(center, size_px - 10), (center - 10, size_px - 34), (center + 10, size_px - 34)], fill=(31, 95, 171))
    if result and result.nearest_obstacle_m is not None:
        draw.text((10, 10), f"nearest {result.nearest_obstacle_m:.2f} m", fill=(30, 37, 45))
    return image


def _encode_pil(image: Image.Image, image_format: str, media_type: str, sequence: int) -> EncodedView:
    buffer = io.BytesIO()
    save_kwargs: dict[str, Any] = {}
    if image_format == "JPEG":
        save_kwargs = {"quality": 72, "optimize": True}
    image.save(buffer, format=image_format, **save_kwargs)
    return EncodedView(
        media_type=media_type,
        payload_b64=base64.b64encode(buffer.getvalue()).decode("ascii"),
        timestamp_s=time(),
        sequence=sequence,
        width=image.width,
        height=image.height,
    )


def _view_message(message_type: str, view: EncodedView) -> dict[str, Any]:
    return {
        "type": message_type,
        "image": view.data_url(),
        "timestamp_s": view.timestamp_s,
        "sequence": view.sequence,
        "width": view.width,
        "height": view.height,
    }


def _make_source(config: WebTeleopConfig) -> CameraSource:
    if config.source == "synthetic":
        return SyntheticCameraSource(fps=config.fps)
    if config.source == "depthai":
        return DepthAICameraSource(
            fps=config.fps,
            usb_speed=config.usb_speed,
            enable_feature_tracks=not config.live_isaac_vslam,
            synchronized_stereo=config.live_isaac_vslam,
            mono_resolution=config.vslam_mono_resolution,
        )
    raise ValueError(f"unsupported source: {config.source}")


def _json_safe_vision(snapshot: dict[str, Any]) -> dict[str, Any]:
    return {
        "status": snapshot["status"],
        "projection": snapshot["projection"],
        "imu": snapshot["imu"],
        "rgb": _view_summary(snapshot["rgb"]),
        "map": _view_summary(snapshot["map"]),
    }


def _view_summary(view: object) -> dict[str, Any] | None:
    if not isinstance(view, EncodedView):
        return None
    return {
        "media_type": view.media_type,
        "timestamp_s": view.timestamp_s,
        "sequence": view.sequence,
        "width": view.width,
        "height": view.height,
    }


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run the SN15 local browser teleop and vision monitor.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--source", choices=("depthai", "synthetic"), default="depthai")
    parser.add_argument("--fps", type=float, default=12.0)
    parser.add_argument("--usb-speed", choices=("auto", "high", "super", "super_plus"), default="high")
    parser.add_argument("--stream-hz", type=float, default=8.0)
    parser.add_argument("--map-hz", type=float, default=2.0)
    parser.add_argument("--max-linear-mps", type=float, default=0.8)
    parser.add_argument("--max-angular-radps", type=float, default=1.0)
    parser.add_argument("--watchdog-timeout-s", type=float, default=0.35)
    parser.add_argument("--real-drive", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--drive-confirm", default="")
    parser.add_argument("--survey-root", default="data/runs/web_surveys")
    parser.add_argument("--run-root", default="data/runs")
    parser.add_argument("--canonical-map-dir", default="maps/map_56.yaml")
    parser.add_argument("--enable-autonomous-navigation", dest="autonomous_navigation", action="store_true")
    parser.add_argument("--navigation-confirm", default="")
    parser.add_argument("--disable-ros-pose-bridge", dest="ros_pose_bridge", action="store_false")
    parser.add_argument("--ros-map-frame", default="map")
    parser.add_argument("--ros-base-frame", default="base_link")
    parser.add_argument("--ros-vslam-odometry-topic", default="/visual_slam/tracking/odometry")
    parser.add_argument("--enable-live-isaac-vslam", dest="live_isaac_vslam", action="store_true")
    parser.add_argument("--vslam-mono-resolution", choices=("400p", "800p"), default="400p")
    args = parser.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    config = WebTeleopConfig(**vars(args))
    app = create_app(config)

    import uvicorn

    uvicorn.run(app, host=config.host, port=config.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
