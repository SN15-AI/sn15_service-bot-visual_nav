from __future__ import annotations

import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_vslam.backends import BackendQualityGate, estimate_isaac_pose_track
from sn15_vslam.exporter import export_vslam_dataset
from sn15_vslam.isaac_runner import build_isaac_command, load_manifest_frames, load_stereo_calibration, run_replay


class VslamBackendTests(TestCase):
    def test_exports_stereo_imu_dataset_for_vslam_runner(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            output_dir = Path(tmpdir) / "export"
            _write_stereo_dataset(dataset_dir)

            report = export_vslam_dataset(dataset_dir, output_dir)

            self.assertEqual(report.frame_sets, 2)
            self.assertEqual(report.imu_samples, 2)
            self.assertTrue((output_dir / "left" / "00000000.png").exists())
            self.assertTrue((output_dir / "right" / "00000000.png").exists())
            self.assertTrue((output_dir / "imu.csv").exists())
            self.assertTrue((output_dir / "manifest.json").exists())

    def test_backend_selector_reports_isaac_unavailable_as_blocking(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            output_dir = Path(tmpdir) / "pose_backends"
            _write_stereo_dataset(dataset_dir)

            selected, results = estimate_isaac_pose_track(
                dataset_dir,
                output_dir,
                BackendQualityGate(min_successful_steps=1),
            )

            self.assertEqual(selected.backend, "isaac_ros_vslam")
            self.assertFalse(selected.usable)
            self.assertEqual(len(results), 1)
            self.assertEqual(results[0].backend, "isaac_ros_vslam")
            self.assertTrue((output_dir / "pose_backend_selection.json").exists())

    def test_backend_selector_accepts_configured_isaac_runner_output(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            output_dir = Path(tmpdir) / "pose_backends"
            _write_stereo_dataset(dataset_dir)
            runner = Path(tmpdir) / "fake_isaac_runner.py"
            runner.write_text(
                "import json, os, pathlib\n"
                "out = pathlib.Path(os.environ['SN15_VSLAM_OUTPUT'])\n"
                "poses = [\n"
                " {'timestamp_s': 1.0, 'x_m': 0.0, 'y_m': 0.0, 'yaw_rad': 0.0, 'quality': 'tracked'},\n"
                " {'timestamp_s': 2.0, 'x_m': 0.7, 'y_m': 0.0, 'yaw_rad': 0.0, 'quality': 'tracked'},\n"
                " {'timestamp_s': 3.0, 'x_m': 0.0, 'y_m': 0.0, 'yaw_rad': 0.0, 'quality': 'tracked'}]\n"
                "(out / 'vslam_trajectory.json').write_text(json.dumps(poses))\n",
                encoding="utf-8",
            )
            previous = os.environ.get("SN15_ISAAC_VSLAM_COMMAND")
            os.environ["SN15_ISAAC_VSLAM_COMMAND"] = f"{os.sys.executable} {runner}"
            try:
                selected, _ = estimate_isaac_pose_track(
                    dataset_dir,
                    output_dir,
                    BackendQualityGate(
                        min_successful_steps=1,
                        min_avg_inliers=0.0,
                        min_trajectory_length_m=0.1,
                        max_loop_error_m=1.0,
                        max_loop_error_ratio=1.0,
                    ),
                )
            finally:
                if previous is None:
                    os.environ.pop("SN15_ISAAC_VSLAM_COMMAND", None)
                else:
                    os.environ["SN15_ISAAC_VSLAM_COMMAND"] = previous

            self.assertEqual(selected.backend, "isaac_ros_vslam")
            self.assertTrue(selected.usable, selected.reason)
            self.assertEqual(len(selected.poses), 3)

    def test_isaac_runner_dry_run_validates_exported_dataset(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            export_dir = Path(tmpdir) / "export"
            output_dir = Path(tmpdir) / "isaac"
            _write_stereo_dataset(dataset_dir)
            export_vslam_dataset(dataset_dir, export_dir)

            report = run_replay(export_dir, output_dir, dry_run=True, max_frames=1)

            self.assertTrue(report.dry_run)
            self.assertEqual(report.exit_reason, "dry-run validation passed")
            self.assertTrue((output_dir / "isaac_runner_report.json").exists())

    def test_isaac_runner_uses_visual_slam_topics(self) -> None:
        command = build_isaac_command()

        self.assertIn("visual_slam/image_0:=left/image_rect_mono", command)
        self.assertIn("visual_slam/image_1:=right/image_rect_mono", command)
        self.assertIn("visual_slam/imu:=camera/imu", command)

    def test_isaac_runner_loads_calibration_baseline(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            export_dir = Path(tmpdir) / "export"
            _write_stereo_dataset(dataset_dir)
            (dataset_dir / "calibration.json").write_text(
                json.dumps(
                    {
                        "cameraData": [
                            [
                                1,
                                {
                                    "width": 640,
                                    "height": 400,
                                    "intrinsicMatrix": [[500.0, 0.0, 320.0], [0.0, 501.0, 200.0], [0.0, 0.0, 1.0]],
                                    "extrinsics": {"translation": {"x": -7.5}},
                                },
                            ],
                            [
                                2,
                                {
                                    "width": 640,
                                    "height": 400,
                                    "intrinsicMatrix": [[502.0, 0.0, 321.0], [0.0, 503.0, 201.0], [0.0, 0.0, 1.0]],
                                    "extrinsics": {"translation": {"x": 7.5}},
                                },
                            ],
                        ],
                        "stereoRectificationData": {"leftCameraSocket": 1, "rightCameraSocket": 2},
                    }
                ),
                encoding="utf-8",
            )
            export_vslam_dataset(dataset_dir, export_dir)

            frames = load_manifest_frames(export_dir, max_frames=1)
            calibration = load_stereo_calibration(export_dir, frames)

            self.assertEqual(calibration.width, 2)
            self.assertAlmostEqual(calibration.left_k[0], 500.0 * 2.0 / 640.0)
            self.assertAlmostEqual(calibration.right_k[0], 502.0 * 2.0 / 640.0)
            self.assertAlmostEqual(calibration.baseline_m, 0.075)


def _write_stereo_dataset(dataset_dir: Path) -> None:
    dataset_dir.mkdir(parents=True)
    (dataset_dir / "manifest.json").write_text(
        json.dumps(
            {
                "health": {"ok": True},
                "capabilities": {"has_stereo": True, "has_imu": True, "booted_usb_speed": "UsbSpeed.HIGH"},
                "frame_counts": {"rgb": 2, "left": 2, "right": 2, "depth": 2, "imu": 2},
            }
        ),
        encoding="utf-8",
    )
    (dataset_dir / "calibration.json").write_text("{}", encoding="utf-8")
    for stream, encoding, payload in (
        ("rgb", "rgb8", b"\x00" * 12),
        ("left", "mono8", b"\x11" * 4),
        ("right", "mono8", b"\x22" * 4),
        ("depth", "depth_u16_le", b"\x01\x00" * 4),
    ):
        stream_dir = dataset_dir / stream
        stream_dir.mkdir()
        for idx, timestamp_ns in enumerate((1_000_000_000, 2_000_000_000)):
            payload_name = f"{idx:08d}.bin"
            (stream_dir / payload_name).write_bytes(payload)
            (stream_dir / f"{idx:08d}.json").write_text(
                json.dumps(
                    {
                        "stream": stream,
                        "timestamp_ns": timestamp_ns,
                        "sequence": idx,
                        "width": 2,
                        "height": 2,
                        "encoding": encoding,
                        "payload_file": payload_name,
                        "depth_valid_ratio": 1.0 if stream == "depth" else None,
                    }
                ),
                encoding="utf-8",
            )
    (dataset_dir / "imu.jsonl").write_text(
        json.dumps({"timestamp_ns": 1_000_000_000, "accel_mps2": [0.0, 0.0, 9.81], "gyro_radps": [0.0, 0.0, 0.0]})
        + "\n"
        + json.dumps({"timestamp_ns": 2_000_000_000, "accel_mps2": [0.0, 0.0, 9.81], "gyro_radps": [0.0, 0.0, 0.0]})
        + "\n",
        encoding="utf-8",
    )
