from pathlib import Path
import sys
from unittest import TestCase

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.depth_obstacle_scan_core import (
    CameraIntrinsics,
    DepthObstacleScanConfig,
    blocked_stop_scan_ranges,
    depth_to_obstacle_scan,
)


class DepthObstacleScanCoreTests(TestCase):
    def test_rejects_floor_height_returns(self) -> None:
        depth = np.full((5, 5), 1.0, dtype=np.float32)
        cfg = DepthObstacleScanConfig(
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            angle_min_rad=-1.0,
            angle_max_rad=1.0,
            angle_increment_rad=0.1,
            row_stride=1,
            col_stride=1,
            min_points_per_bin=1,
            self_mask_front_m=0.0,
            self_mask_rear_m=0.0,
            self_mask_half_width_m=0.0,
        )

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=2.0, cy=-38.0), cfg)

        self.assertEqual(result.sampled_points, 25)
        self.assertEqual(result.valid_depth_points, 25)
        self.assertEqual(result.projected_points, 25)
        self.assertEqual(result.obstacle_points, 0)
        self.assertGreater(result.floor_rejected_points, 0)
        self.assertTrue(all(np.isinf(value) for value in result.ranges))

    def test_keeps_obstacle_height_returns(self) -> None:
        depth = np.zeros((5, 5), dtype=np.float32)
        depth[2, 2] = 1.0
        cfg = DepthObstacleScanConfig(
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            angle_min_rad=-1.0,
            angle_max_rad=1.0,
            angle_increment_rad=0.1,
            row_stride=1,
            col_stride=1,
            min_points_per_bin=1,
            self_mask_front_m=0.0,
            self_mask_rear_m=0.0,
            self_mask_half_width_m=0.0,
        )

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=2.0, cy=2.0), cfg)

        self.assertEqual(result.sampled_points, 25)
        self.assertEqual(result.valid_depth_points, 1)
        self.assertEqual(result.projected_points, 1)
        self.assertEqual(result.obstacle_points, 1)
        self.assertTrue(any(np.isfinite(value) for value in result.ranges))

    def test_reports_sample_count_when_no_valid_depth_is_available(self) -> None:
        depth = np.zeros((4, 6), dtype=np.float32)
        cfg = DepthObstacleScanConfig(row_stride=2, col_stride=3)

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=3.0, cy=2.0), cfg)

        self.assertEqual(result.sampled_points, 4)
        self.assertEqual(result.valid_depth_points, 0)
        self.assertEqual(result.projected_points, 0)
        self.assertEqual(result.obstacle_points, 0)
        self.assertTrue(all(np.isinf(value) for value in result.ranges))

    def test_depth_health_counts_clear_space_beyond_obstacle_scan_range(self) -> None:
        depth = np.full((4, 6), 4.0, dtype=np.float32)
        cfg = DepthObstacleScanConfig(row_stride=2, col_stride=3, range_max_m=2.5)

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=3.0, cy=2.0), cfg)

        self.assertEqual(result.sampled_points, 4)
        self.assertEqual(result.valid_depth_points, 4)
        self.assertEqual(result.projected_points, 4)
        self.assertEqual(result.obstacle_points, 0)
        self.assertTrue(all(np.isinf(value) for value in result.ranges))

    def test_masks_robot_body_returns(self) -> None:
        depth = np.zeros((5, 5), dtype=np.float32)
        depth[2, 2] = 0.05
        cfg = DepthObstacleScanConfig(
            camera_x_m=0.26,
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            range_min_m=0.01,
            range_max_m=2.5,
            angle_min_rad=-1.0,
            angle_max_rad=1.0,
            angle_increment_rad=0.1,
            row_stride=1,
            col_stride=1,
            self_mask_front_m=0.34,
            self_mask_rear_m=0.34,
            self_mask_half_width_m=0.25,
        )

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=2.0, cy=2.0), cfg)

        self.assertEqual(result.obstacle_points, 0)
        self.assertEqual(result.self_rejected_points, 1)

    def test_default_mask_keeps_obstacles_in_front_of_robot_body(self) -> None:
        depth = np.zeros((5, 5), dtype=np.float32)
        depth[2, 2] = 0.36
        cfg = DepthObstacleScanConfig(
            camera_x_m=0.26,
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            range_min_m=0.01,
            range_max_m=2.5,
            angle_min_rad=-1.0,
            angle_max_rad=1.0,
            angle_increment_rad=0.1,
            row_stride=1,
            col_stride=1,
        )

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=2.0, cy=2.0), cfg)

        self.assertEqual(result.obstacle_points, 1)
        self.assertEqual(result.self_rejected_points, 0)

    def test_navigation_mask_rejects_near_front_body_returns(self) -> None:
        depth = np.zeros((5, 5), dtype=np.float32)
        depth[2, 2] = 0.24
        cfg = DepthObstacleScanConfig(
            camera_x_m=0.26,
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            range_min_m=0.01,
            range_max_m=2.5,
            angle_min_rad=-1.0,
            angle_max_rad=1.0,
            angle_increment_rad=0.1,
            row_stride=1,
            col_stride=1,
            min_points_per_bin=1,
            self_mask_front_m=0.55,
            self_mask_rear_m=0.34,
            self_mask_half_width_m=0.32,
        )

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=2.0, cy=2.0), cfg)

        self.assertEqual(result.obstacle_points, 0)
        self.assertEqual(result.self_rejected_points, 1)

    def test_filters_scan_bins_without_enough_depth_support(self) -> None:
        depth = np.zeros((5, 7), dtype=np.float32)
        depth[2, 3] = 1.0
        depth[2, 4] = 1.0
        cfg = DepthObstacleScanConfig(
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            angle_min_rad=-0.5,
            angle_max_rad=0.5,
            angle_increment_rad=0.2,
            row_stride=1,
            col_stride=1,
            min_points_per_bin=2,
            self_mask_front_m=0.0,
            self_mask_rear_m=0.0,
            self_mask_half_width_m=0.0,
        )

        supported = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=3.0, cy=2.0), cfg)

        self.assertTrue(any(np.isfinite(value) for value in supported.ranges))

        depth[2, 4] = 0.0
        unsupported = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=3.0, cy=2.0), cfg)

        self.assertEqual(unsupported.obstacle_points, 1)
        self.assertTrue(all(np.isinf(value) for value in unsupported.ranges))

    def test_row_roi_rejects_top_and_bottom_depth_bands(self) -> None:
        depth = np.zeros((10, 5), dtype=np.float32)
        depth[0, 2] = 1.0
        depth[5, 2] = 1.0
        depth[9, 2] = 1.0
        cfg = DepthObstacleScanConfig(
            camera_z_m=0.45,
            min_obstacle_height_m=0.10,
            max_obstacle_height_m=1.2,
            angle_min_rad=-1.0,
            angle_max_rad=1.0,
            angle_increment_rad=0.1,
            row_stride=1,
            col_stride=1,
            row_min_ratio=0.2,
            row_max_ratio=0.8,
            min_points_per_bin=1,
            self_mask_front_m=0.0,
            self_mask_rear_m=0.0,
            self_mask_half_width_m=0.0,
        )

        result = depth_to_obstacle_scan(depth, CameraIntrinsics(fx=100.0, fy=100.0, cx=2.0, cy=5.0), cfg)

        self.assertEqual(result.sampled_points, 30)
        self.assertEqual(result.valid_depth_points, 1)
        self.assertEqual(result.obstacle_points, 1)

    def test_rejects_invalid_config(self) -> None:
        with self.assertRaisesRegex(ValueError, "min_obstacle_height"):
            DepthObstacleScanConfig(min_obstacle_height_m=-0.1).validate()
        with self.assertRaisesRegex(ValueError, "min_points_per_bin"):
            DepthObstacleScanConfig(min_points_per_bin=0).validate()
        with self.assertRaisesRegex(ValueError, "row ROI"):
            DepthObstacleScanConfig(row_min_ratio=0.9, row_max_ratio=0.2).validate()

    def test_blocked_stop_scan_ranges_fill_every_bin_at_range_min(self) -> None:
        cfg = DepthObstacleScanConfig(angle_min_rad=-0.2, angle_max_rad=0.2, angle_increment_rad=0.2, range_min_m=0.15)

        ranges = blocked_stop_scan_ranges(cfg)

        self.assertEqual(ranges, (0.15, 0.15, 0.15))
