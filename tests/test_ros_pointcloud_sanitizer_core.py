from pathlib import Path
import sys
from unittest import TestCase

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.pointcloud_sanitizer_core import sanitize_xyz_points


class PointcloudSanitizerCoreTests(TestCase):
    def test_sanitizer_removes_zero_nan_and_out_of_depth_range_points(self) -> None:
        points = np.array(
            [
                [0.0, 0.0, 0.0],
                [0.1, 0.0, 0.119],
                [0.1, 0.0, 0.12],
                [0.2, 0.1, 2.5],
                [0.2, 0.1, 3.1],
                [float("nan"), 0.0, 1.0],
            ],
            dtype=np.float32,
        )

        filtered = sanitize_xyz_points(points, min_depth_m=0.12, max_depth_m=3.0)

        self.assertEqual(filtered.shape, (2, 3))
        np.testing.assert_allclose(filtered, np.array([[0.1, 0.0, 0.12], [0.2, 0.1, 2.5]], dtype=np.float32))

    def test_sanitizer_validates_depth_range(self) -> None:
        with self.assertRaisesRegex(ValueError, "max_depth_m"):
            sanitize_xyz_points(np.zeros((1, 3), dtype=np.float32), min_depth_m=1.0, max_depth_m=1.0)

    def test_sanitizer_voxel_downsamples_points(self) -> None:
        points = np.array(
            [
                [0.00, 0.00, 1.00],
                [0.01, 0.01, 1.01],
                [0.10, 0.00, 1.00],
            ],
            dtype=np.float32,
        )

        filtered = sanitize_xyz_points(points, min_depth_m=0.12, max_depth_m=3.0, voxel_leaf_m=0.05)

        self.assertEqual(filtered.shape, (2, 3))

    def test_sanitizer_rejects_sparse_voxel_outliers(self) -> None:
        points = np.array(
            [
                [0.00, 0.00, 1.00],
                [0.01, 0.01, 1.01],
                [0.02, 0.01, 1.00],
                [0.50, 0.00, 1.00],
            ],
            dtype=np.float32,
        )

        filtered = sanitize_xyz_points(
            points,
            min_depth_m=0.12,
            max_depth_m=3.0,
            voxel_leaf_m=0.05,
            min_points_per_voxel=3,
        )

        self.assertEqual(filtered.shape, (1, 3))

    def test_sanitizer_limits_max_points_deterministically(self) -> None:
        points = np.column_stack(
            [
                np.linspace(0.0, 1.0, 10, dtype=np.float32),
                np.zeros(10, dtype=np.float32),
                np.ones(10, dtype=np.float32),
            ]
        )

        filtered = sanitize_xyz_points(points, min_depth_m=0.12, max_depth_m=3.0, max_points=4)

        self.assertEqual(filtered.shape, (4, 3))
