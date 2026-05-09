from unittest import TestCase

from sn15_mapping.depth_projector import DatasetProjectionReport


class DatasetProjectionReportTests(TestCase):
    def test_report_shape(self) -> None:
        report = DatasetProjectionReport(
            dataset_dir="dataset",
            evaluated_frames=1,
            frames_with_obstacles=1,
            avg_occupied_cells=10.0,
            avg_projected_points=20.0,
            nearest_obstacle_m=1.5,
        )

        self.assertEqual(report.frames_with_obstacles, 1)
