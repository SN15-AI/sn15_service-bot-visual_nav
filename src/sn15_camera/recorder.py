from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import time

from .depthai_source import DepthAICameraSource
from .health import CameraHealthMonitor, CameraHealthStatus
from .streams import CameraFrame, CameraSource, FeatureTrackSample, ImuSample, SyntheticCameraSource


@dataclass(frozen=True)
class RecordingSummary:
    output_dir: str
    duration_s: float
    frame_counts: dict[str, int]
    capabilities: dict[str, object]
    metadata_files: dict[str, str]
    health: CameraHealthStatus


class DatasetRecorder:
    def __init__(self, source: CameraSource, health: CameraHealthMonitor) -> None:
        self.source = source
        self.health = health

    def record(self, output_dir: Path, duration_s: float, warmup_s: float = 0.0) -> RecordingSummary:
        output_dir.mkdir(parents=True, exist_ok=True)
        frame_counts: dict[str, int] = {}
        imu_path = output_dir / "imu.jsonl"
        feature_files: dict[str, object] = {}
        manifest_path = output_dir / "manifest.json"
        metadata_files: dict[str, str] = {}
        start_s = time()

        calibration_json = self.source.calibration_json()
        if calibration_json is not None:
            calibration_path = output_dir / "calibration.json"
            calibration_path.write_text(calibration_json, encoding="utf-8")
            metadata_files["calibration"] = calibration_path.name

        try:
            with imu_path.open("w", encoding="utf-8") as imu_file:
                for sample in self.source.frames(duration_s=duration_s + warmup_s):
                    if time() - start_s < warmup_s:
                        continue
                    self.health.observe(sample)
                    if isinstance(sample, CameraFrame):
                        frame_counts[sample.stream] = frame_counts.get(sample.stream, 0) + 1
                        self._write_frame(output_dir, sample)
                    elif isinstance(sample, FeatureTrackSample):
                        frame_counts[sample.stream] = frame_counts.get(sample.stream, 0) + 1
                        feature_file = feature_files.get(sample.stream)
                        if feature_file is None:
                            path = output_dir / f"{sample.stream}.jsonl"
                            feature_file = path.open("w", encoding="utf-8")
                            feature_files[sample.stream] = feature_file
                            metadata_files[sample.stream] = path.name
                        feature_file.write(json.dumps(asdict(sample), sort_keys=True) + "\n")
                    else:
                        frame_counts["imu"] = frame_counts.get("imu", 0) + 1
                        imu_file.write(json.dumps(asdict(sample), sort_keys=True) + "\n")
        finally:
            for feature_file in feature_files.values():
                feature_file.close()

        elapsed_s = time() - start_s
        summary = RecordingSummary(
            output_dir=str(output_dir),
            duration_s=elapsed_s,
            frame_counts=frame_counts,
            capabilities=self.source.capabilities(),
            metadata_files=metadata_files,
            health=self.health.status(include_stale=False),
        )
        manifest_path.write_text(json.dumps(_summary_to_json(summary), indent=2, sort_keys=True), encoding="utf-8")
        return summary

    @staticmethod
    def _write_frame(output_dir: Path, frame: CameraFrame) -> None:
        stream_dir = output_dir / frame.stream
        stream_dir.mkdir(parents=True, exist_ok=True)
        meta_path = stream_dir / f"{frame.sequence:08d}.json"
        payload_path = stream_dir / f"{frame.sequence:08d}.bin"
        payload_path.write_bytes(frame.payload)
        meta = asdict(frame)
        meta.pop("payload")
        meta["payload_file"] = payload_path.name
        meta_path.write_text(json.dumps(meta, indent=2, sort_keys=True), encoding="utf-8")


def build_source(name: str, fps: float, usb_speed: str = "high") -> CameraSource:
    if name == "synthetic":
        return SyntheticCameraSource(fps=fps)
    if name == "depthai":
        return DepthAICameraSource(fps=fps, usb_speed=usb_speed)
    raise ValueError(f"unknown source: {name}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Record OAK-D/SN15 camera datasets.")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--warmup", type=float, default=2.0)
    parser.add_argument("--source", choices=("depthai", "synthetic"), default="depthai")
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--usb-speed", choices=("auto", "high", "super", "super_plus"), default="auto")
    parser.add_argument("--max-frame-age", type=float, default=0.25)
    parser.add_argument("--min-depth-valid-ratio", type=float, default=0.18)
    args = parser.parse_args(argv)

    try:
        source = build_source(args.source, args.fps, args.usb_speed)
        recorder = DatasetRecorder(
            source=source,
            health=CameraHealthMonitor(
                max_frame_age_s=args.max_frame_age,
                min_depth_valid_ratio=args.min_depth_valid_ratio,
                required_streams=source.required_streams(),
            ),
        )
        summary = recorder.record(args.output, args.duration, warmup_s=args.warmup)
    except RuntimeError as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, indent=2, sort_keys=True))
        return 3

    print(json.dumps(_summary_to_json(summary), indent=2, sort_keys=True))
    return 0 if summary.health.ok else 2


def _summary_to_json(summary: RecordingSummary) -> dict[str, object]:
    return {
        "output_dir": summary.output_dir,
        "duration_s": summary.duration_s,
        "frame_counts": summary.frame_counts,
        "capabilities": summary.capabilities,
        "metadata_files": summary.metadata_files,
        "health": asdict(summary.health),
    }


if __name__ == "__main__":
    raise SystemExit(main())
