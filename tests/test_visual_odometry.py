from __future__ import annotations

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

import numpy as np

from sn15_camera.dataset import RecordedDataset
from sn15_mapping.visual_odometry import (
    VisualOdometryConfig,
    estimate_visual_trajectory,
    resample_visual_poses,
    write_visual_odometry,
)


class VisualOdometryTests(TestCase):
    def test_estimates_forward_motion_from_oak_feature_tracks_and_depth(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir)
            _write_feature_dataset(dataset_dir)

            dataset = RecordedDataset(dataset_dir)
            poses, report = estimate_visual_trajectory(
                dataset,
                VisualOdometryConfig(min_matches=8, min_inliers=6, max_match_residual_m=0.05),
            )

            self.assertEqual(report.successful_steps, 4)
            self.assertEqual(report.rejected_steps, 0)
            self.assertGreaterEqual(report.avg_inliers, 10.0)
            self.assertGreater(poses[-1].x_m, 0.06)
            self.assertLess(abs(poses[-1].y_m), 0.06)

    def test_writes_visual_odometry_artifacts(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            output_dir = Path(tmpdir) / "vio"
            _write_feature_dataset(dataset_dir)

            report = write_visual_odometry(
                dataset_dir,
                output_dir,
                VisualOdometryConfig(min_matches=8, min_inliers=6, max_match_residual_m=0.05),
            )

            self.assertEqual(report.successful_steps, 4)
            self.assertTrue((output_dir / "visual_trajectory.json").exists())
            self.assertTrue((output_dir / "visual_odometry_report.json").exists())

    def test_resamples_visual_poses_to_depth_frame_times(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir)
            _write_feature_dataset(dataset_dir)
            poses, _ = estimate_visual_trajectory(
                RecordedDataset(dataset_dir),
                VisualOdometryConfig(min_matches=8, min_inliers=6, max_match_residual_m=0.05),
            )

            resampled = resample_visual_poses(poses, [1.0, 3.0, 5.0])

            self.assertEqual(len(resampled), 3)
            self.assertGreater(resampled[1].x_m, 0.03)

def _write_feature_dataset(dataset_dir: Path, *, depth_mm_values: tuple[int, ...] = (1000, 950, 900, 850, 800)) -> None:
    dataset_dir.mkdir(parents=True, exist_ok=True)
    (dataset_dir / "manifest.json").write_text(
        json.dumps(
            {
                "health": {"ok": True},
                "capabilities": {"has_stereo": True, "has_imu": True, "booted_usb_speed": "UsbSpeed.HIGH"},
                "frame_counts": {"depth": 5, "features_left": 5, "imu": 5},
            }
        ),
        encoding="utf-8",
    )
    depth_dir = dataset_dir / "depth"
    depth_dir.mkdir()
    left_dir = dataset_dir / "left"
    left_dir.mkdir()
    timestamps = [1_000_000_000 * idx for idx in range(1, 6)]
    for idx, timestamp_ns in enumerate(timestamps):
        depth = np.full((100, 100), depth_mm_values[idx], dtype="<u2")
        payload_name = f"{idx:08d}.bin"
        depth.tofile(depth_dir / payload_name)
        (depth_dir / f"{idx:08d}.json").write_text(
            json.dumps(
                {
                    "stream": "depth",
                    "timestamp_ns": timestamp_ns,
                    "sequence": idx,
                    "width": 100,
                    "height": 100,
                    "encoding": "depth_u16_le",
                    "payload_file": payload_name,
                    "depth_valid_ratio": 1.0,
                }
            ),
            encoding="utf-8",
        )
        left_payload = f"{idx:08d}.bin"
        (left_dir / left_payload).write_bytes(b"\x00" * 10_000)
        (left_dir / f"{idx:08d}.json").write_text(
            json.dumps(
                {
                    "stream": "left",
                    "timestamp_ns": timestamp_ns,
                    "sequence": idx,
                    "width": 100,
                    "height": 100,
                    "encoding": "mono8",
                    "payload_file": left_payload,
                    "depth_valid_ratio": None,
                }
            ),
            encoding="utf-8",
        )
    features_a = [{"id": idx, "x": 30 + idx, "y": 35 + (idx % 10)} for idx in range(20)]
    feature_lines = [
        json.dumps({"stream": "features_left", "timestamp_ns": timestamp_ns, "sequence": idx, "features": features_a})
        for idx, timestamp_ns in enumerate(timestamps)
    ]
    (dataset_dir / "features_left.jsonl").write_text("\n".join(feature_lines) + "\n", encoding="utf-8")
    imu_lines = [json.dumps({"timestamp_ns": timestamp_ns, "gyro_radps": [0.0, 0.0, 0.0]}) for timestamp_ns in timestamps]
    (dataset_dir / "imu.jsonl").write_text("\n".join(imu_lines) + "\n", encoding="utf-8")
