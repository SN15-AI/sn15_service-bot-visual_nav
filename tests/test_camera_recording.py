from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_camera.health import CameraHealthMonitor
from sn15_camera.recorder import DatasetRecorder
from sn15_camera.streams import CameraFrame, FeatureTrackSample, SyntheticCameraSource


class FeatureSource(SyntheticCameraSource):
    def required_streams(self) -> tuple[str, ...]:
        return ("features_left",)

    def frames(self, duration_s: float | None = None):
        yield FeatureTrackSample(
            stream="features_left",
            timestamp_ns=1,
            sequence=7,
            features=({"id": 1, "x": 10.0, "y": 20.0, "age": 3},),
        )


class CameraRecordingTests(TestCase):
    def test_synthetic_recording_writes_manifest_and_streams(self) -> None:
        with TemporaryDirectory() as tmpdir:
            recorder = DatasetRecorder(
                source=SyntheticCameraSource(fps=4.0),
                health=CameraHealthMonitor(max_frame_age_s=2.0, min_depth_valid_ratio=0.18),
            )

            summary = recorder.record(Path(tmpdir), duration_s=0.3)

            self.assertTrue(summary.health.ok)
            self.assertGreaterEqual(summary.frame_counts["rgb"], 1)
            self.assertTrue((Path(tmpdir) / "manifest.json").exists())
            self.assertTrue((Path(tmpdir) / "rgb" / "00000000.bin").exists())
            self.assertTrue((Path(tmpdir) / "depth" / "00000000.json").exists())
            self.assertTrue((Path(tmpdir) / "imu.jsonl").exists())

    def test_recording_writes_oak_feature_tracks(self) -> None:
        with TemporaryDirectory() as tmpdir:
            recorder = DatasetRecorder(
                source=FeatureSource(fps=4.0),
                health=CameraHealthMonitor(max_frame_age_s=2.0, min_depth_valid_ratio=0.18, required_streams=("features_left",)),
            )

            summary = recorder.record(Path(tmpdir), duration_s=0.1)

            self.assertTrue(summary.health.ok)
            self.assertEqual(summary.frame_counts["features_left"], 1)
            self.assertTrue((Path(tmpdir) / "features_left.jsonl").exists())

    def test_health_monitor_flags_dropped_frames(self) -> None:
        monitor = CameraHealthMonitor(max_frame_age_s=2.0, min_depth_valid_ratio=0.18, required_streams=("depth",))
        monitor.observe(
            CameraFrame(
                stream="depth",
                timestamp_ns=1,
                width=2,
                height=2,
                encoding="depth_u16_le",
                payload=b"\x01\x00" * 4,
                depth_valid_ratio=0.5,
                sequence=0,
            )
        )
        monitor.observe(
            CameraFrame(
                stream="depth",
                timestamp_ns=2,
                width=2,
                height=2,
                encoding="depth_u16_le",
                payload=b"\x01\x00" * 4,
                depth_valid_ratio=0.5,
                sequence=2,
            )
        )

        status = monitor.status()

        self.assertFalse(status.ok)
        self.assertEqual(status.dropped_frames["depth"], 1)
