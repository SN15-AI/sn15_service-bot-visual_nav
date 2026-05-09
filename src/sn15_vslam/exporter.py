from __future__ import annotations

import argparse
import csv
import json
import shutil
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from PIL import Image

from sn15_camera.dataset import RecordedDataset, RecordedFrame


@dataclass(frozen=True)
class VslamExportReport:
    dataset_dir: str
    output_dir: str
    frame_sets: int
    imu_samples: int
    calibration_exported: bool
    format_version: str = "sn15_vslam_stereo_imu_v1"


def export_vslam_dataset(dataset_dir: Path, output_dir: Path, *, tolerance_ms: float = 35.0) -> VslamExportReport:
    dataset = RecordedDataset(dataset_dir)
    frame_sets = [frame_set for frame_set in dataset.synced_frames(tolerance_ms=tolerance_ms) if frame_set.left and frame_set.right]
    output_dir.mkdir(parents=True, exist_ok=True)
    left_dir = output_dir / "left"
    right_dir = output_dir / "right"
    left_dir.mkdir(exist_ok=True)
    right_dir.mkdir(exist_ok=True)

    associations: list[dict[str, object]] = []
    for index, frame_set in enumerate(frame_sets):
        assert frame_set.left is not None
        assert frame_set.right is not None
        left_name = f"{index:08d}.png"
        right_name = f"{index:08d}.png"
        _write_mono_png(frame_set.left, left_dir / left_name)
        _write_mono_png(frame_set.right, right_dir / right_name)
        associations.append(
            {
                "timestamp_ns": frame_set.timestamp_ns,
                "timestamp_s": frame_set.timestamp_ns / 1_000_000_000.0,
                "left": f"left/{left_name}",
                "right": f"right/{right_name}",
                "left_sequence": frame_set.left.sequence,
                "right_sequence": frame_set.right.sequence,
                "max_skew_ms": frame_set.max_skew_ms,
            }
        )

    _write_imu_csv(output_dir / "imu.csv", dataset.imu_samples)
    calibration_exported = False
    calibration_path = dataset_dir / "calibration.json"
    if calibration_path.exists():
        shutil.copyfile(calibration_path, output_dir / "calibration.json")
        calibration_exported = True
    manifest = {
        "format": "sn15_vslam_stereo_imu_v1",
        "source_dataset": str(dataset_dir),
        "frame_sets": len(associations),
        "imu_samples": len(dataset.imu_samples),
        "calibration_exported": calibration_exported,
        "associations": associations,
        "notes": [
            "Stereo images are synchronized left/right mono PNGs from the OAK-D.",
            "IMU CSV columns are timestamp_ns, accel_x_mps2, accel_y_mps2, accel_z_mps2, gyro_x_radps, gyro_y_radps, gyro_z_radps.",
            "This export is the stable handoff format for an Isaac ROS Visual SLAM runner.",
        ],
    }
    (output_dir / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True), encoding="utf-8")
    report = VslamExportReport(str(dataset_dir), str(output_dir), len(associations), len(dataset.imu_samples), calibration_exported)
    (output_dir / "export_report.json").write_text(json.dumps(asdict(report), indent=2, sort_keys=True), encoding="utf-8")
    return report


def _write_mono_png(frame: RecordedFrame, output_path: Path) -> None:
    if frame.encoding != "mono8":
        raise ValueError(f"expected mono8 frame for VSLAM export, got {frame.encoding}")
    raw = Path(frame.payload_path).read_bytes()
    array = np.frombuffer(raw, dtype=np.uint8).reshape((frame.height, frame.width))
    Image.fromarray(array, mode="L").save(output_path)


def _write_imu_csv(output_path: Path, imu_samples: list[dict[str, object]]) -> None:
    with output_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                "timestamp_ns",
                "accel_x_mps2",
                "accel_y_mps2",
                "accel_z_mps2",
                "gyro_x_radps",
                "gyro_y_radps",
                "gyro_z_radps",
            ]
        )
        for sample in imu_samples:
            accel = sample.get("accel_mps2", (0.0, 0.0, 0.0))
            gyro = sample.get("gyro_radps", (0.0, 0.0, 0.0))
            writer.writerow(
                [
                    int(sample["timestamp_ns"]),
                    float(accel[0]),
                    float(accel[1]),
                    float(accel[2]),
                    float(gyro[0]),
                    float(gyro[1]),
                    float(gyro[2]),
                ]
            )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export an SN15 OAK-D survey into a stereo+IMU VSLAM handoff dataset.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--sync-tolerance-ms", type=float, default=35.0)
    args = parser.parse_args(argv)

    report = export_vslam_dataset(args.dataset_dir, args.output or (args.dataset_dir / "vslam_export"), tolerance_ms=args.sync_tolerance_ms)
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0 if report.frame_sets > 0 and report.imu_samples > 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
