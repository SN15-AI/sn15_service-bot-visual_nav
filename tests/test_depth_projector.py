from unittest import TestCase

import numpy as np

from sn15_mapping.depth_projector import CameraIntrinsics, DepthProjectionConfig, DepthToGridProjector


class DepthProjectorTests(TestCase):
    def test_projects_depth_obstacle_into_grid(self) -> None:
        depth = np.zeros((8, 8), dtype=np.uint16)
        depth[3:5, 3:5] = 1500
        projector = DepthToGridProjector(
            DepthProjectionConfig(
                grid_width_m=4.0,
                grid_height_m=4.0,
                resolution_m=0.1,
                camera_height_m=0.8,
                camera_pitch_deg=0.0,
                sample_stride=1,
                inflation_radius_m=0.0,
            )
        )

        _, result = projector.project(depth, CameraIntrinsics(fx=8.0, fy=8.0, cx=4.0, cy=4.0))

        self.assertGreater(result.projected_points, 0)
        self.assertGreater(result.occupied_cells, 0)
        self.assertAlmostEqual(result.nearest_obstacle_m or 0.0, 1.5)

    def test_rejects_floor_points_below_height_threshold(self) -> None:
        depth = np.full((4, 4), 1000, dtype=np.uint16)
        projector = DepthToGridProjector(
            DepthProjectionConfig(
                camera_height_m=0.8,
                camera_pitch_deg=0.0,
                min_obstacle_height_m=2.0,
                sample_stride=1,
            )
        )

        _, result = projector.project(depth, CameraIntrinsics(fx=4.0, fy=4.0, cx=2.0, cy=2.0))

        self.assertEqual(result.projected_points, 0)
