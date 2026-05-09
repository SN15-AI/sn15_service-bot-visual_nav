from unittest import TestCase

from sn15_camera.streams import SyntheticCameraSource
from sn15_mapping.depth_projector import DepthProjectionConfig
from sn15_navigation.local_pipeline import LocalNavigationConfig
from sn15_shadow.runner import ShadowModeConfig, ShadowModeRunner


class ShadowRunnerTests(TestCase):
    def test_synthetic_shadow_processes_depth_frames(self) -> None:
        runner = ShadowModeRunner(
            source=SyntheticCameraSource(fps=4.0),
            mapping_config=DepthProjectionConfig(sample_stride=8),
            navigation_config=LocalNavigationConfig(),
            shadow_config=ShadowModeConfig(duration_s=0.4, warmup_s=0.0, max_frames=2),
        )

        report = runner.run()

        self.assertGreaterEqual(report.frames_seen, 1)
        self.assertGreaterEqual(report.frames_processed, 1)

    def test_shadow_report_exposes_latency_metrics(self) -> None:
        runner = ShadowModeRunner(
            source=SyntheticCameraSource(fps=4.0),
            mapping_config=DepthProjectionConfig(sample_stride=8),
            navigation_config=LocalNavigationConfig(),
            shadow_config=ShadowModeConfig(duration_s=0.3, warmup_s=0.0, max_frames=1),
        )

        report = runner.run()

        self.assertGreaterEqual(report.max_processing_ms, report.avg_processing_ms)
