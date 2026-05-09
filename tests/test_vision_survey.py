from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_mapping.vision_survey import run_vision_survey


class VisionSurveyTests(TestCase):
    def test_synthetic_survey_is_vision_only(self) -> None:
        with TemporaryDirectory() as tmpdir:
            summary = run_vision_survey(
                output_dir=Path(tmpdir) / "survey",
                duration_s=0.2,
                warmup_s=0.0,
                fps=5.0,
                source_name="synthetic",
            )

            self.assertFalse(summary.lidar_used)
            self.assertEqual(summary.mode, "oakd_imu_vision_only")
            self.assertTrue((Path(summary.output_dir) / "vision_survey_manifest.json").exists())
            self.assertIn("depth", summary.camera["frame_counts"])

    def test_survey_can_include_dry_run_drive_segments(self) -> None:
        with TemporaryDirectory() as tmpdir:
            summary = run_vision_survey(
                output_dir=Path(tmpdir) / "survey",
                duration_s=0.2,
                warmup_s=0.0,
                fps=5.0,
                source_name="synthetic",
                drive_segments=1,
                real_drive=False,
            )

            self.assertEqual(len(summary.motion_steps), 1)
            self.assertTrue(summary.motion_steps[0].accepted)
