from __future__ import annotations

import base64
import tempfile
import unittest
from pathlib import Path

from sn15_drive.four_inch_canalyst import FourInchDriveConfig
from sn15_camera.streams import CameraFrame, ImuSample, time_ns
from sn15_navigation.occupancy_grid import GridCell, OccupancyGrid
from sn15_web.teleop_server import TeleopDrive, TeleopSurveyRecorder, list_generated_maps, load_canonical_map, occupancy_grid_to_image


class TeleopDriveTests(unittest.TestCase):
    def test_dry_run_clamps_and_inverts_right_motor(self) -> None:
        drive = TeleopDrive(
            real_drive=False,
            arm_token="",
            drive_confirm="",
            max_linear_mps=0.05,
            max_angular_radps=0.12,
            watchdog_timeout_s=0.2,
            drive_config=FourInchDriveConfig(max_wheel_rpm=80),
        )
        drive.start()
        try:
            status = drive.command(5.0, 5.0, source="test")
        finally:
            drive.close()

        self.assertEqual(status["last_command"]["linear_mps"], 0.05)
        self.assertEqual(status["last_command"]["angular_radps"], 0.12)
        self.assertFalse(status["real_drive"])
        self.assertLessEqual(abs(status["journal_tail"][-1]["left_rpm"]), 80)
        self.assertLessEqual(abs(status["journal_tail"][-1]["right_rpm"]), 80)

    def test_real_drive_requires_existing_hardware_arm_contract(self) -> None:
        with self.assertRaises(ValueError):
            TeleopDrive(
                real_drive=True,
                arm_token="",
                drive_confirm="",
                max_linear_mps=0.05,
                max_angular_radps=0.12,
                watchdog_timeout_s=0.2,
            )


class MapImageTests(unittest.TestCase):
    def test_occupancy_grid_image_encodes_as_png(self) -> None:
        grid = OccupancyGrid(width=8, height=8, resolution_m=0.05)
        grid.set(GridCell(3, 4), 100)

        image = occupancy_grid_to_image(grid, size_px=64)

        self.assertEqual(image.size, (64, 64))
        encoded = base64.b64encode(image.tobytes())
        self.assertGreater(len(encoded), 0)


class TeleopSurveyRecorderTests(unittest.TestCase):
    def test_records_frames_imu_commands_and_manifest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TeleopSurveyRecorder(survey_root=Path(tmp))
            status = recorder.start(calibration_json="{}", capabilities={"mxid": "synthetic"})
            self.assertTrue(status["active"])
            output_dir = Path(status["output_dir"])

            timestamp = time_ns()
            recorder.observe(
                CameraFrame(
                    stream="rgb",
                    timestamp_ns=timestamp,
                    width=2,
                    height=1,
                    encoding="rgb8",
                    payload=bytes([0, 1, 2, 3, 4, 5]),
                    sequence=1,
                )
            )
            recorder.observe(ImuSample(timestamp_ns=timestamp, accel_mps2=(0.0, 0.0, 9.81), gyro_radps=(0.0, 0.0, 0.0), sequence=1))
            recorder.stop()

            self.assertTrue((output_dir / "manifest.json").exists())
            self.assertTrue((output_dir / "rgb" / "00000001.bin").exists())
            self.assertTrue((output_dir / "imu.jsonl").exists())


class GeneratedMapsTests(unittest.TestCase):
    def test_lists_generated_floor_maps(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            survey = root / "survey_test"
            map_dir = survey / "floor_map"
            map_dir.mkdir(parents=True)
            (map_dir / "floor_map.png").write_bytes(b"png")
            (map_dir / "floor_map_report.json").write_text('{"processed_depth_frames": 3, "occupied_points": 4}', encoding="utf-8")
            (survey / "manifest.json").write_text('{"duration_s": 5.0, "frame_counts": {"rgb": 2}}', encoding="utf-8")

            maps = list_generated_maps(root)

            self.assertEqual(len(maps), 1)
            self.assertEqual(maps[0]["survey_name"], "survey_test")
            self.assertEqual(maps[0]["processed_depth_frames"], 3)
            self.assertEqual(maps[0]["duration_s"], 5.0)

    def test_loads_canonical_map_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            current = Path(tmp)
            (current / "map.json").write_text('{"source_survey": "survey_test", "width_px": 3}', encoding="utf-8")

            payload = load_canonical_map(current)

            self.assertTrue(payload["available"])
            self.assertEqual(payload["metadata"]["source_survey"], "survey_test")


if __name__ == "__main__":
    unittest.main()
