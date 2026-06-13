from unittest import TestCase

from sn15_bringup.occupancy_grid_accumulator_core import GridSpec, merge_occupancy_grid


class OccupancyGridAccumulatorCoreTests(TestCase):
    def test_shifted_windows_are_accumulated(self) -> None:
        first = merge_occupancy_grid(
            None,
            GridSpec(resolution=1.0, width=2, height=1, origin_x=0.0, origin_y=0.0),
            (0, 100),
        )

        merged = merge_occupancy_grid(
            first,
            GridSpec(resolution=1.0, width=2, height=1, origin_x=2.0, origin_y=0.0),
            (0, 100),
        )

        self.assertEqual(merged.spec.width, 4)
        self.assertEqual(merged.spec.height, 1)
        self.assertEqual(merged.spec.origin_x, 0.0)
        self.assertEqual(merged.data, (0, 100, 0, 100))

    def test_unknown_incoming_cells_do_not_erase_known_history(self) -> None:
        first = merge_occupancy_grid(
            None,
            GridSpec(resolution=1.0, width=2, height=1, origin_x=0.0, origin_y=0.0),
            (0, 100),
        )

        merged = merge_occupancy_grid(
            first,
            GridSpec(resolution=1.0, width=2, height=1, origin_x=0.0, origin_y=0.0),
            (-1, -1),
        )

        self.assertEqual(merged.data, (0, 100))

    def test_free_observation_clears_stale_occupied_noise(self) -> None:
        first = merge_occupancy_grid(
            None,
            GridSpec(resolution=1.0, width=1, height=1, origin_x=0.0, origin_y=0.0),
            (100,),
        )

        merged = merge_occupancy_grid(
            first,
            GridSpec(resolution=1.0, width=1, height=1, origin_x=0.0, origin_y=0.0),
            (0,),
        )

        self.assertEqual(merged.data, (0,))

    def test_repeated_occupied_observations_keep_strongest_value(self) -> None:
        first = merge_occupancy_grid(
            None,
            GridSpec(resolution=1.0, width=1, height=1, origin_x=0.0, origin_y=0.0),
            (80,),
        )

        merged = merge_occupancy_grid(
            first,
            GridSpec(resolution=1.0, width=1, height=1, origin_x=0.0, origin_y=0.0),
            (100,),
        )

        self.assertEqual(merged.data, (100,))
