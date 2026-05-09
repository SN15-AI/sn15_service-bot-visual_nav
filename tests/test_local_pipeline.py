from unittest import TestCase

import numpy as np

from sn15_mapping.depth_projector import CameraIntrinsics, DepthProjectionConfig
from sn15_navigation.local_pipeline import LocalNavigationConfig, LocalNavigationPipeline
from sn15_navigation.local_pipeline import _nearest_traversable_goal
from sn15_navigation.occupancy_grid import GridCell, OCCUPIED, OccupancyGrid
from sn15_navigation.geometry import Point2D


class LocalPipelineTests(TestCase):
    def test_stops_when_depth_has_no_obstacle_distance(self) -> None:
        depth = np.zeros((16, 16), dtype=np.uint16)
        pipeline = LocalNavigationPipeline(
            DepthProjectionConfig(
                grid_width_m=4.0,
                grid_height_m=4.0,
                resolution_m=0.1,
                sample_stride=1,
                inflation_radius_m=0.1,
            ),
            LocalNavigationConfig(goal_forward_m=2.0, max_linear_mps=0.4),
        )

        result = pipeline.run(depth, CameraIntrinsics(fx=16.0, fy=16.0, cx=8.0, cy=8.0))

        self.assertFalse(result.ok)
        self.assertGreater(result.path_points, 0)
        self.assertEqual(result.safe_command.linear_mps, 0.0)

    def test_nearest_traversable_goal_moves_off_obstacle(self) -> None:
        grid = OccupancyGrid(width=10, height=10, resolution_m=0.1)
        desired = Point2D(0.55, 0.55)
        blocked = grid.world_to_cell(desired)
        grid.set(blocked, OCCUPIED)

        goal = _nearest_traversable_goal(grid, desired)

        self.assertNotEqual(grid.world_to_cell(goal), blocked)

    def test_stops_when_obstacle_blocks_start(self) -> None:
        depth = np.zeros((16, 16), dtype=np.uint16)
        depth[:, :] = 500
        pipeline = LocalNavigationPipeline(
            DepthProjectionConfig(
                grid_width_m=4.0,
                grid_height_m=4.0,
                resolution_m=0.1,
                camera_height_m=0.8,
                camera_pitch_deg=0.0,
                sample_stride=1,
                inflation_radius_m=0.4,
            ),
            LocalNavigationConfig(goal_forward_m=2.0),
        )

        result = pipeline.run(depth, CameraIntrinsics(fx=16.0, fy=16.0, cx=8.0, cy=8.0))

        self.assertEqual(result.safe_command.linear_mps, 0.0)
