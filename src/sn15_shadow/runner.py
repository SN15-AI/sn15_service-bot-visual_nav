from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic

import numpy as np

from sn15_camera.depthai_source import DepthAICameraSource
from sn15_camera.streams import CameraFrame, CameraSource, SyntheticCameraSource
from sn15_drive.interface import CommandEnvelope, DriveController, DriveSafetyConfig
from sn15_drive.interface_types import DriveCommandResult
from sn15_drive.journal import DriveJournal
from sn15_mapping.calibration import intrinsics_from_calibration_json
from sn15_mapping.depth_projector import DepthProjectionConfig
from sn15_navigation.local_pipeline import LocalNavigationConfig, LocalNavigationPipeline, LocalNavigationResult


@dataclass(frozen=True)
class ShadowModeConfig:
    duration_s: float = 10.0
    warmup_s: float = 2.0
    min_depth_valid_ratio: float = 0.05
    max_frames: int = 0


@dataclass(frozen=True)
class ShadowModeReport:
    frames_seen: int
    frames_processed: int
    ok_frames: int
    stopped_frames: int
    dropped_low_depth_frames: int
    avg_processing_ms: float
    max_processing_ms: float
    avg_safe_linear_mps: float
    min_nearest_obstacle_m: float | None
    last_result: LocalNavigationResult | None
    last_drive_result: DriveCommandResult | None


class ShadowModeRunner:
    """Runs perception/navigation live without any motor side effects."""

    def __init__(
        self,
        source: CameraSource,
        mapping_config: DepthProjectionConfig,
        navigation_config: LocalNavigationConfig,
        shadow_config: ShadowModeConfig,
        drive_controller: DriveController | None = None,
    ) -> None:
        self.source = source
        self.pipeline = LocalNavigationPipeline(mapping_config, navigation_config)
        self.shadow_config = shadow_config
        self.drive_controller = drive_controller

    def run(self) -> ShadowModeReport:
        calibration_json = self.source.calibration_json()
        frames_seen = 0
        frames_processed = 0
        ok_frames = 0
        stopped_frames = 0
        dropped_low_depth_frames = 0
        processing_ms: list[float] = []
        safe_linear: list[float] = []
        nearest_values: list[float] = []
        last_result: LocalNavigationResult | None = None
        last_drive_result: DriveCommandResult | None = None
        start = monotonic()

        for sample in self.source.frames(duration_s=self.shadow_config.duration_s + self.shadow_config.warmup_s):
            if monotonic() - start < self.shadow_config.warmup_s:
                continue
            if not isinstance(sample, CameraFrame) or sample.stream != "depth":
                continue
            frames_seen += 1
            if self.shadow_config.max_frames and frames_processed >= self.shadow_config.max_frames:
                break
            depth = _depth_frame_to_array(sample)
            depth_valid_ratio = float(np.count_nonzero(depth)) / float(depth.size)
            if depth_valid_ratio < self.shadow_config.min_depth_valid_ratio:
                dropped_low_depth_frames += 1
                continue

            intrinsics = intrinsics_from_calibration_json(calibration_json, sample)
            frame_start = monotonic()
            result = self.pipeline.run(depth, intrinsics)
            elapsed_ms = (monotonic() - frame_start) * 1000.0

            frames_processed += 1
            ok_frames += 1 if result.ok else 0
            stopped_frames += 1 if result.safe_command.linear_mps == 0.0 else 0
            processing_ms.append(elapsed_ms)
            safe_linear.append(result.safe_command.linear_mps)
            if result.nearest_obstacle_m is not None:
                nearest_values.append(result.nearest_obstacle_m)
            last_result = result
            if self.drive_controller is not None:
                last_drive_result = self.drive_controller.submit(
                    CommandEnvelope.now(result.safe_command, source="shadow")
                )

        return ShadowModeReport(
            frames_seen=frames_seen,
            frames_processed=frames_processed,
            ok_frames=ok_frames,
            stopped_frames=stopped_frames,
            dropped_low_depth_frames=dropped_low_depth_frames,
            avg_processing_ms=sum(processing_ms) / len(processing_ms) if processing_ms else 0.0,
            max_processing_ms=max(processing_ms) if processing_ms else 0.0,
            avg_safe_linear_mps=sum(safe_linear) / len(safe_linear) if safe_linear else 0.0,
            min_nearest_obstacle_m=min(nearest_values) if nearest_values else None,
            last_result=last_result,
            last_drive_result=last_drive_result,
        )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run read-only live SN15 autonomy shadow mode.")
    parser.add_argument("--source", choices=("depthai", "synthetic"), default="depthai")
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--warmup", type=float, default=2.0)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--usb-speed", choices=("auto", "high", "super", "super_plus"), default="auto")
    parser.add_argument("--sample-stride", type=int, default=4)
    parser.add_argument("--resolution-m", type=float, default=0.05)
    parser.add_argument("--goal-forward-m", type=float, default=3.0)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--min-processed-frames", type=int, default=1)
    parser.add_argument("--max-processing-ms", type=float, default=300.0)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--exercise-null-drive", action="store_true")
    parser.add_argument("--arm-null-drive", action="store_true")
    parser.add_argument("--drive-journal", type=Path)
    args = parser.parse_args(argv)

    source: CameraSource
    if args.source == "synthetic":
        source = SyntheticCameraSource(fps=args.fps)
    else:
        source = DepthAICameraSource(fps=args.fps, usb_speed=args.usb_speed)

    drive_controller = None
    if args.exercise_null_drive:
        drive_controller = DriveController(
            config=DriveSafetyConfig(),
            journal=DriveJournal(args.drive_journal) if args.drive_journal else None,
        )
        if args.arm_null_drive:
            drive_controller.arm("ARM_SN15_DRIVE")

    report = ShadowModeRunner(
        source=source,
        mapping_config=DepthProjectionConfig(sample_stride=args.sample_stride, resolution_m=args.resolution_m),
        navigation_config=LocalNavigationConfig(goal_forward_m=args.goal_forward_m),
        shadow_config=ShadowModeConfig(
            duration_s=args.duration,
            warmup_s=args.warmup,
            max_frames=args.max_frames,
        ),
        drive_controller=drive_controller,
    ).run()
    payload = json.dumps(asdict(report), indent=2, sort_keys=True)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(payload, encoding="utf-8")
    print(payload)
    passed = (
        report.frames_processed >= args.min_processed_frames
        and report.max_processing_ms <= args.max_processing_ms
    )
    return 0 if passed else 2


def _depth_frame_to_array(frame: CameraFrame) -> np.ndarray:
    if frame.encoding != "depth_u16_le":
        raise ValueError(f"expected depth_u16_le, got {frame.encoding}")
    return np.frombuffer(frame.payload, dtype="<u2").reshape((frame.height, frame.width))


if __name__ == "__main__":
    raise SystemExit(main())
