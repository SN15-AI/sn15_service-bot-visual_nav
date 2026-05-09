from __future__ import annotations

import argparse
import asyncio
import base64
import io
import json
import logging
import threading
from contextlib import asynccontextmanager
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic, sleep, time
from typing import Any

import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from PIL import Image, ImageDraw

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
from sn15_mapping.canonical_map import MapAlignment, export_canonical_map
from sn15_mapping.calibration import CameraIntrinsics, intrinsics_from_calibration_json
from sn15_mapping.depth_projector import DepthProjectionConfig, DepthProjectionResult, DepthToGridProjector
from sn15_navigation.controller import VelocityCommand
from sn15_navigation.occupancy_grid import FREE, OCCUPIED, UNKNOWN, OccupancyGrid

LOGGER = logging.getLogger(__name__)
STATIC_DIR = Path(__file__).with_name("static")


@dataclass(frozen=True)
class WebTeleopConfig:
    host: str = "127.0.0.1"
    port: int = 8080
    source: str = "depthai"
    fps: float = 12.0
    usb_speed: str = "super"
    stream_hz: float = 8.0
    map_hz: float = 2.0
    max_linear_mps: float = 0.05
    max_angular_radps: float = 0.12
    watchdog_timeout_s: float = 0.35
    real_drive: bool = False
    arm_token: str = ""
    drive_confirm: str = ""
    survey_root: str = "data/runs/web_surveys"
    canonical_map_dir: str = "data/maps/current"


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


class LiveVisionState:
    def __init__(
        self,
        source: CameraSource,
        map_config: DepthProjectionConfig | None = None,
        survey_recorder: "TeleopSurveyRecorder | None" = None,
    ) -> None:
        self.source = source
        self.map_config = map_config or DepthProjectionConfig(sample_stride=6)
        self.survey_recorder = survey_recorder
        self._projector = DepthToGridProjector(self.map_config)
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._latest_rgb: EncodedView | None = None
        self._latest_map: EncodedView | None = None
        self._latest_projection: DepthProjectionResult | None = None
        self._latest_imu: ImuSample | None = None
        self._status: dict[str, Any] = {"running": False, "error": None}
        self._calibration_json: str | None = None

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
                    if self.survey_recorder is not None:
                        self.survey_recorder.observe(item)
                    if isinstance(item, ImuSample):
                        with self._lock:
                            self._latest_imu = item
                        continue
                    if item.stream == "rgb":
                        rgb = self._encode_rgb(item)
                        with self._lock:
                            self._latest_rgb = rgb
                    elif item.stream == "depth":
                        map_view, projection = self._encode_map(item)
                        with self._lock:
                            self._latest_map = map_view
                            self._latest_projection = projection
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

    def _encode_map(self, frame: CameraFrame) -> tuple[EncodedView, DepthProjectionResult]:
        if frame.encoding != "depth_u16_le":
            raise ValueError(f"unsupported depth encoding: {frame.encoding}")
        depth = np.frombuffer(frame.payload, dtype="<u2").reshape((frame.height, frame.width))
        intrinsics = intrinsics_from_calibration_json(self._calibration_json, frame)
        grid, result = self._projector.project(depth, intrinsics)
        image = occupancy_grid_to_image(grid, result, size_px=520)
        return _encode_pil(image, "PNG", "image/png", frame.sequence), result


class TeleopSurveyRecorder:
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
            self._capabilities = capabilities
            self._last_error = None
            self._active_dir = output_dir
            return self.status_locked()

    def stop(self) -> dict[str, Any]:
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
            if self._active_dir is None:
                return
            try:
                if isinstance(item, CameraFrame):
                    self._frame_counts[item.stream] = self._frame_counts.get(item.stream, 0) + 1
                    DatasetRecorder._write_frame(self._active_dir, item)
                elif isinstance(item, FeatureTrackSample):
                    self._frame_counts[item.stream] = self._frame_counts.get(item.stream, 0) + 1
                    feature_file = self._feature_files.get(item.stream)
                    if feature_file is None:
                        feature_file = (self._active_dir / f"{item.stream}.jsonl").open("w", encoding="utf-8")
                        self._feature_files[item.stream] = feature_file
                    feature_file.write(json.dumps(asdict(item), sort_keys=True) + "\n")
                    feature_file.flush()
                elif self._imu_file is not None:
                    self._frame_counts["imu"] = self._frame_counts.get("imu", 0) + 1
                    self._imu_file.write(json.dumps(asdict(item), sort_keys=True) + "\n")
                    self._imu_file.flush()
            except Exception as exc:  # pragma: no cover - disk failures are environment-dependent
                self._last_error = str(exc)

    def observe_command(self, command: VelocityCommand, rpm: RpmCommand, *, source: str, real_drive: bool) -> None:
        with self._lock:
            if self._active_dir is None or self._commands_file is None:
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
            self._commands_file.write(json.dumps(entry, sort_keys=True) + "\n")
            self._commands_file.flush()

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
            "last_error": self._last_error,
        }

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
            },
            "notes": [
                "Recorded from SN15 web teleop live stream.",
                "Inputs are OAK-D RGB, stereo depth, calibration, IMU, OAK hardware feature tracks, and teleop velocity commands.",
                "LiDAR is intentionally not used.",
            ],
        }
        (self._active_dir / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True), encoding="utf-8")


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
            self._last_command = command
            self._last_command_s = monotonic()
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


def create_app(config: WebTeleopConfig) -> FastAPI:
    survey_recorder = TeleopSurveyRecorder(Path(config.survey_root))
    vision = LiveVisionState(_make_source(config), survey_recorder=survey_recorder)
    drive = TeleopDrive(
        real_drive=config.real_drive,
        arm_token=config.arm_token,
        drive_confirm=config.drive_confirm,
        max_linear_mps=config.max_linear_mps,
        max_angular_radps=config.max_angular_radps,
        watchdog_timeout_s=config.watchdog_timeout_s,
        survey_recorder=survey_recorder,
    )

    @asynccontextmanager
    async def lifespan(_: FastAPI):
        vision.start()
        drive.start()
        try:
            yield
        finally:
            drive.close()
            vision.stop()

    app = FastAPI(title="SN15 Vision Teleop", version="0.1.0", lifespan=lifespan)

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html")

    @app.get("/api/status")
    async def status() -> JSONResponse:
        return JSONResponse(
            {
                "config": {**asdict(config), "arm_token": "***" if config.arm_token else ""},
                "drive": drive.status(),
                "vision": _json_safe_vision(vision.snapshot()),
                "survey": survey_recorder.status(),
            }
        )

    @app.get("/api/maps")
    async def maps() -> JSONResponse:
        return JSONResponse({"maps": list_generated_maps(Path(config.survey_root))})

    @app.get("/api/maps/{survey_name}/image")
    async def map_image(survey_name: str) -> FileResponse:
        path = _safe_survey_dir(Path(config.survey_root), survey_name) / "floor_map" / "floor_map.png"
        if not path.exists():
            return FileResponse(STATIC_DIR / "missing-map.png", status_code=404)
        return FileResponse(path)

    @app.get("/api/maps/{survey_name}/report")
    async def map_report(survey_name: str) -> JSONResponse:
        report_path = _safe_survey_dir(Path(config.survey_root), survey_name) / "floor_map" / "floor_map_report.json"
        if not report_path.exists():
            return JSONResponse({"error": "map report not found"}, status_code=404)
        return JSONResponse(json.loads(report_path.read_text(encoding="utf-8")))

    @app.get("/api/canonical-map")
    async def canonical_map() -> JSONResponse:
        return JSONResponse(load_canonical_map(Path(config.canonical_map_dir)))

    @app.get("/api/canonical-map/image")
    async def canonical_map_image() -> FileResponse:
        image_path = Path(config.canonical_map_dir) / "map.png"
        if not image_path.exists():
            return FileResponse(STATIC_DIR / "missing-map.png", status_code=404)
        return FileResponse(image_path)

    @app.post("/api/canonical-map/{survey_name}")
    async def set_canonical_map(survey_name: str, payload: dict[str, Any]) -> JSONResponse:
        survey_dir = _safe_survey_dir(Path(config.survey_root), survey_name)
        report = export_canonical_map(
            survey_dir,
            Path(config.canonical_map_dir),
            MapAlignment(
                rotation_deg=float(payload.get("rotation_deg", 0.0)),
                scale=float(payload.get("scale", 1.0)),
                origin_x_m=float(payload.get("origin_x_m", 0.0)),
                origin_y_m=float(payload.get("origin_y_m", 0.0)),
                yaw_offset_deg=float(payload.get("yaw_offset_deg", 0.0)),
            ),
        )
        return JSONResponse(asdict(report))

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
                    state = drive.command(payload.get("linear", 0.0), payload.get("angular", 0.0), source="websocket")
                elif message_type == "stop":
                    state = drive.stop(reason=payload.get("reason", "websocket_stop"))
                elif message_type == "record_start":
                    snap = vision.snapshot()
                    capabilities = snap["status"].get("capabilities", {}) if isinstance(snap["status"], dict) else {}
                    state = drive.status()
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
            drive.stop(reason="websocket_disconnect")
        except Exception:
            drive.stop(reason="websocket_error")
            raise

    @app.websocket("/ws/stream")
    async def stream_socket(websocket: WebSocket) -> None:
        await websocket.accept()
        min_period_s = 1.0 / max(config.stream_hz, 0.1)
        map_period_s = 1.0 / max(config.map_hz, 0.1)
        last_rgb_seq = -1
        last_map_seq = -1
        last_map_sent_s = 0.0
        try:
            while True:
                snap = vision.snapshot()
                rgb = snap["rgb"]
                if isinstance(rgb, EncodedView) and rgb.sequence != last_rgb_seq:
                    await websocket.send_json(_view_message("video", rgb))
                    last_rgb_seq = rgb.sequence
                map_view = snap["map"]
                now = monotonic()
                if isinstance(map_view, EncodedView) and map_view.sequence != last_map_seq and now - last_map_sent_s >= map_period_s:
                    await websocket.send_json(
                        {
                            **_view_message("map", map_view),
                            "projection": snap["projection"],
                        }
                    )
                    last_map_seq = map_view.sequence
                    last_map_sent_s = now
                await websocket.send_json(
                    {
                        "type": "telemetry",
                        "vision": snap["status"],
                        "imu": snap["imu"],
                        "drive": drive.status(),
                        "survey": survey_recorder.status(),
                    }
                )
                await asyncio.sleep(min_period_s)
        except WebSocketDisconnect:
            return

    return app


def list_generated_maps(survey_root: Path) -> list[dict[str, Any]]:
    if not survey_root.exists():
        return []
    maps: list[dict[str, Any]] = []
    for survey_dir in sorted((path for path in survey_root.iterdir() if path.is_dir()), key=lambda path: path.stat().st_mtime, reverse=True):
        map_path = survey_dir / "floor_map" / "floor_map.png"
        report_path = survey_dir / "floor_map" / "floor_map_report.json"
        manifest_path = survey_dir / "manifest.json"
        if not map_path.exists():
            continue
        report = _read_json_if_exists(report_path)
        manifest = _read_json_if_exists(manifest_path)
        maps.append(
            {
                "survey_name": survey_dir.name,
                "survey_dir": str(survey_dir),
                "image_url": f"/api/maps/{survey_dir.name}/image",
                "report_url": f"/api/maps/{survey_dir.name}/report",
                "generated_time_s": map_path.stat().st_mtime,
                "duration_s": manifest.get("duration_s"),
                "frame_counts": manifest.get("frame_counts", {}),
                "processed_depth_frames": report.get("processed_depth_frames"),
                "occupied_points": report.get("occupied_points"),
                "trajectory_length_m": report.get("trajectory_length_m"),
                "estimated_loop_closure_error_m": report.get("estimated_loop_closure_error_m"),
                "map_width_px": report.get("map_width_px"),
                "map_height_px": report.get("map_height_px"),
            }
        )
    return maps


def load_canonical_map(canonical_dir: Path) -> dict[str, Any]:
    metadata_path = canonical_dir / "map.json"
    if not metadata_path.exists():
        return {"available": False}
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    return {
        "available": True,
        "metadata": metadata,
        "image_url": "/api/canonical-map/image",
    }


def _safe_survey_dir(survey_root: Path, survey_name: str) -> Path:
    if "/" in survey_name or "\\" in survey_name or survey_name in ("", ".", ".."):
        raise ValueError("invalid survey name")
    survey_dir = (survey_root / survey_name).resolve()
    root = survey_root.resolve()
    if root not in survey_dir.parents and survey_dir != root:
        raise ValueError("invalid survey path")
    return survey_dir


def _read_json_if_exists(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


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
        return DepthAICameraSource(fps=config.fps, usb_speed=config.usb_speed)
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
    parser.add_argument("--usb-speed", choices=("auto", "high", "super", "super_plus"), default="super")
    parser.add_argument("--stream-hz", type=float, default=8.0)
    parser.add_argument("--map-hz", type=float, default=2.0)
    parser.add_argument("--max-linear-mps", type=float, default=0.05)
    parser.add_argument("--max-angular-radps", type=float, default=0.12)
    parser.add_argument("--watchdog-timeout-s", type=float, default=0.35)
    parser.add_argument("--real-drive", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--drive-confirm", default="")
    parser.add_argument("--survey-root", default="data/runs/web_surveys")
    parser.add_argument("--canonical-map-dir", default="data/maps/current")
    args = parser.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    config = WebTeleopConfig(**vars(args))
    app = create_app(config)

    import uvicorn

    uvicorn.run(app, host=config.host, port=config.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
