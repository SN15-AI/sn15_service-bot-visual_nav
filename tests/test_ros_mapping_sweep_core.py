from __future__ import annotations

from unittest import TestCase

from sn15_bringup.mapping_sweep_core import SweepConfig, SweepState, front_clearance_m, update_forward_sweep


class MappingSweepCoreTests(TestCase):
    def test_front_clearance_uses_only_center_sector(self) -> None:
        clearance = front_clearance_m(
            [0.4, 1.2, 0.9, 0.3],
            angle_min=-0.6,
            angle_increment=0.4,
            range_min=0.2,
            range_max=3.0,
            front_half_angle_rad=0.25,
        )

        self.assertAlmostEqual(clearance or 0.0, 0.9)

    def test_forward_sweep_moves_until_distance_reached(self) -> None:
        config = SweepConfig(leg_distance_m=0.5, linear_mps=0.05, min_front_clearance_m=0.7)
        state, speed, reason = update_forward_sweep(
            SweepState(),
            x_m=0.0,
            y_m=0.0,
            clearance_m=1.0,
            elapsed_s=0.0,
            config=config,
        )
        self.assertEqual(reason, "moving")
        self.assertGreater(speed, 0.0)

        state, speed, reason = update_forward_sweep(
            state,
            x_m=0.51,
            y_m=0.0,
            clearance_m=1.0,
            elapsed_s=5.0,
            config=config,
        )

        self.assertEqual(reason, "reached")
        self.assertEqual(speed, 0.0)
        self.assertTrue(state.finished)

    def test_forward_sweep_blocks_on_close_obstacle(self) -> None:
        state, speed, reason = update_forward_sweep(
            SweepState(started=True),
            x_m=0.0,
            y_m=0.0,
            clearance_m=0.4,
            elapsed_s=1.0,
            config=SweepConfig(min_front_clearance_m=0.7),
        )

        self.assertEqual(reason, "blocked")
        self.assertEqual(speed, 0.0)
        self.assertTrue(state.blocked)
