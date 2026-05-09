from unittest import TestCase

from sn15_navigation.local_pipeline import DatasetNavigationReport


class DatasetNavigationReportTests(TestCase):
    def test_report_shape(self) -> None:
        report = DatasetNavigationReport(
            dataset_dir="dataset",
            evaluated_frames=3,
            ok_frames=2,
            stopped_frames=1,
            avg_safe_linear_mps=0.2,
            min_nearest_obstacle_m=1.5,
        )

        self.assertEqual(report.ok_frames, 2)
