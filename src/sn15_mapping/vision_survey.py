from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import time

from sn15_camera.health import CameraHealthMonitor
from sn15_camera.recorder import DatasetRecorder, RecordingSummary, build_source
from sn15_drive.roast_compatible_motion import ROAST_COMPAT_CONFIRMATION, run_roast_compatible_motion
from sn15_drive.safety_audit import SafetyAuditLog


@dataclass(frozen=True)
class SurveyMotionStep:
    distance_m: float
    speed_mps: float
    accepted: bool
    reason: str


@dataclass(frozen=True)
class VisionSurveySummary:
    output_dir: str
    started_wall_time_s: float
    mode: str
    lidar_used: bool
    camera: dict[str, object]
    motion_steps: tuple[SurveyMotionStep, ...]
    notes: tuple[str, ...]


def run_vision_survey(
    *,
    output_dir: Path,
    duration_s: float,
    warmup_s: float = 3.0,
    fps: float = 10.0,
    source_name: str = "depthai",
    usb_speed: str = "auto",
    drive_segments: int = 0,
    segment_distance_m: float = 0.5,
    segment_speed_mps: float = 0.05,
    real_drive: bool = False,
    arm_token: str = "",
    drive_confirmation: str = "",
) -> VisionSurveySummary:
    if source_name not in ("depthai", "synthetic"):
        raise ValueError("vision survey supports only OAK-D/depthai or synthetic sources")
    output_dir.mkdir(parents=True, exist_ok=True)
    started = time()
    source = build_source(source_name, fps=fps, usb_speed=usb_speed)
    recorder = DatasetRecorder(
        source=source,
        health=CameraHealthMonitor(
            max_frame_age_s=0.25,
            min_depth_valid_ratio=0.18,
            required_streams=source.required_streams(),
        ),
    )
    recording = recorder.record(output_dir, duration_s, warmup_s=warmup_s)
    motion_steps = []
    audit = SafetyAuditLog(output_dir / "drive_audit.jsonl")
    for _ in range(drive_segments):
        result = run_roast_compatible_motion(
            distance_m=segment_distance_m,
            speed_mps=segment_speed_mps,
            real_hardware=real_drive,
            arm_token=arm_token,
            real_hardware_confirmation=drive_confirmation,
            audit_log=audit,
        )
        motion_steps.append(
            SurveyMotionStep(
                distance_m=segment_distance_m,
                speed_mps=segment_speed_mps,
                accepted=result.accepted,
                reason=result.reason,
            )
        )
        if not result.accepted:
            break

    summary = VisionSurveySummary(
        output_dir=str(output_dir),
        started_wall_time_s=started,
        mode="oakd_imu_vision_only",
        lidar_used=False,
        camera=_recording_summary(recording),
        motion_steps=tuple(motion_steps),
        notes=(
            "LiDAR is intentionally disabled/out of scope for this mapping mode.",
            "Mapping inputs are OAK-D RGB, stereo depth, calibration, and IMU only.",
        ),
    )
    (output_dir / "vision_survey_manifest.json").write_text(
        json.dumps(asdict(summary), indent=2, sort_keys=True),
        encoding="utf-8",
    )
    return summary


def _recording_summary(summary: RecordingSummary) -> dict[str, object]:
    return {
        "output_dir": summary.output_dir,
        "duration_s": summary.duration_s,
        "frame_counts": summary.frame_counts,
        "capabilities": summary.capabilities,
        "metadata_files": summary.metadata_files,
        "health": asdict(summary.health),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="OAK-D + IMU vision-only mapping survey recorder.")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--warmup", type=float, default=3.0)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--source", choices=("depthai", "synthetic"), default="depthai")
    parser.add_argument("--usb-speed", choices=("auto", "high", "super", "super_plus"), default="auto")
    parser.add_argument("--drive-segments", type=int, default=0)
    parser.add_argument("--segment-distance", type=float, default=0.5)
    parser.add_argument("--segment-speed", type=float, default=0.05)
    parser.add_argument("--real-drive", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--drive-confirm", default="", help=f"Required for real drive: {ROAST_COMPAT_CONFIRMATION}")
    args = parser.parse_args(argv)

    try:
        summary = run_vision_survey(
            output_dir=args.output,
            duration_s=args.duration,
            warmup_s=args.warmup,
            fps=args.fps,
            source_name=args.source,
            usb_speed=args.usb_speed,
            drive_segments=args.drive_segments,
            segment_distance_m=args.segment_distance,
            segment_speed_mps=args.segment_speed,
            real_drive=args.real_drive,
            arm_token=args.arm_token,
            drive_confirmation=args.drive_confirm,
        )
    except RuntimeError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, indent=2, sort_keys=True))
        return 3
    print(json.dumps(asdict(summary), indent=2, sort_keys=True))
    return 0 if summary.camera["health"]["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
