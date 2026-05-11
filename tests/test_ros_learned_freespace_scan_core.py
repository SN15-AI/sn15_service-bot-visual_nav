from __future__ import annotations

from math import isfinite
from unittest import TestCase

from sn15_bringup.learned_freespace_scan_core import (
    LearnedFreespaceScanConfig,
    OccupancyGridSpec,
    occupancy_grid_to_scan,
)


class LearnedFreespaceScanCoreTests(TestCase):
    def test_converts_occupied_cells_to_scan_ranges(self) -> None:
        data = [0] * 100
        data[5 * 10 + 8] = 100
        grid = OccupancyGridSpec(
            width=10,
            height=10,
            resolution_m=0.1,
            origin_x_m=0.0,
            origin_y_m=-0.5,
            frame_id="base_link",
            data=tuple(data),
        )

        result = occupancy_grid_to_scan(
            grid,
            LearnedFreespaceScanConfig(
                angle_min_rad=-0.8,
                angle_max_rad=0.8,
                angle_increment_rad=0.1,
                min_free_cells=20,
            ),
        )

        self.assertTrue(result.valid)
        self.assertEqual(result.occupied_cells, 1)
        self.assertEqual(result.used_occupied_cells, 1)
        self.assertTrue(any(isfinite(value) for value in result.ranges))

    def test_unknown_cells_do_not_block_by_default(self) -> None:
        grid = OccupancyGridSpec(
            width=5,
            height=5,
            resolution_m=0.1,
            origin_x_m=0.0,
            origin_y_m=-0.25,
            frame_id="base_link",
            data=tuple([-1] * 25),
        )

        result = occupancy_grid_to_scan(
            grid,
            LearnedFreespaceScanConfig(min_free_cells=0, min_occupied_cells=0),
        )

        self.assertTrue(result.valid)
        self.assertEqual(result.unknown_cells, 25)
        self.assertEqual(result.used_occupied_cells, 0)
        self.assertFalse(any(isfinite(value) for value in result.ranges))

    def test_rejects_wrong_frame(self) -> None:
        grid = OccupancyGridSpec(
            width=5,
            height=5,
            resolution_m=0.1,
            origin_x_m=0.0,
            origin_y_m=-0.25,
            frame_id="odom",
            data=tuple([0] * 25),
        )

        result = occupancy_grid_to_scan(
            grid,
            LearnedFreespaceScanConfig(output_frame="base_link", min_occupied_cells=0),
        )

        self.assertFalse(result.valid)
        self.assertIn("does not match", result.reason)

    def test_rejects_too_little_freespace_evidence(self) -> None:
        data = [100] * 25
        grid = OccupancyGridSpec(
            width=5,
            height=5,
            resolution_m=0.1,
            origin_x_m=0.0,
            origin_y_m=-0.25,
            frame_id="base_link",
            data=tuple(data),
        )

        result = occupancy_grid_to_scan(grid, LearnedFreespaceScanConfig(min_free_cells=5))

        self.assertFalse(result.valid)
        self.assertIn("free cells", result.reason)
