from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_camera.health import CameraHealthMonitor
from sn15_camera.recorder import DatasetRecorder
from sn15_camera.streams import CameraFrame, FeatureTrackSample, SyntheticCameraSource
from sn15_camera.depthai_source import DepthAICameraSource, _duration_to_ns, _message_group_item, _mono_resolution, _queue_size, _stream_priority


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
    def test_depthai_live_vslam_stream_selection_uses_synchronized_stereo_without_features(self) -> None:
        source = DepthAICameraSource(enable_feature_tracks=False, synchronized_stereo=True)

        class Capabilities:
            has_stereo = True
            has_imu = True

        source._capabilities = Capabilities()

        self.assertEqual(source.required_streams(), ("rgb", "stereo_pair", "depth", "imu"))

    def test_depthai_default_stream_selection_keeps_feature_tracks(self) -> None:
        source = DepthAICameraSource(enable_feature_tracks=True, synchronized_stereo=False)

        class Capabilities:
            has_stereo = True
            has_imu = True

        source._capabilities = Capabilities()

        self.assertEqual(source.required_streams(), ("rgb", "left", "right", "depth", "features_left", "features_right", "imu"))

    def test_depthai_latency_sensitive_queues_are_small(self) -> None:
        self.assertEqual(_queue_size("stereo_pair"), 2)
        self.assertEqual(_queue_size("imu"), 8)

    def test_depthai_stream_priority_services_vslam_before_display_streams(self) -> None:
        streams = sorted(("rgb", "depth", "imu", "stereo_pair"), key=_stream_priority)

        self.assertEqual(streams, ["stereo_pair", "imu", "rgb", "depth"])

    def test_message_group_item_supports_mapping_style_groups(self) -> None:
        group = {"left": object()}

        self.assertIs(_message_group_item(group, "left"), group["left"])

    def test_depthai_duration_timestamp_converts_to_nanoseconds(self) -> None:
        class Duration:
            def total_seconds(self) -> float:
                return 1.25

        self.assertEqual(_duration_to_ns(Duration()), 1_250_000_000)

    def test_depthai_mono_resolution_rejects_unknown_value(self) -> None:
        class Dai:
            class MonoCameraProperties:
                class SensorResolution:
                    THE_400_P = "400"
                    THE_800_P = "800"

        self.assertEqual(_mono_resolution(Dai, "400p"), "400")
        self.assertEqual(_mono_resolution(Dai, "800p"), "800")
        with self.assertRaises(ValueError):
            _mono_resolution(Dai, "720p")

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
