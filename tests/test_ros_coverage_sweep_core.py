from __future__ import annotations

import math
from unittest import TestCase

from sn15_bringup.coverage_sweep_core import (
    CoverageSweepConfig,
    CoverageSweepState,
    SectorClearance,
    SweepPose,
    is_executable_motion,
    is_fail_closed_stop_scan,
    scan_sector_clearance,
    update_coverage_sweep,
)


class CoverageSweepCoreTests(TestCase):
    def test_scan_sector_clearance_splits_front_left_and_right(self) -> None:
        config = CoverageSweepConfig(front_half_angle_rad=0.2, side_min_angle_rad=0.3, side_max_angle_rad=0.8)

        clearance = scan_sector_clearance(
            [0.7, 1.2, 0.9, 0.6, 1.4],
            angle_min=-0.8,
            angle_increment=0.4,
            range_min=0.2,
            range_max=3.0,
            config=config,
        )

        self.assertAlmostEqual(clearance.right_m or 0.0, 0.7)
        self.assertAlmostEqual(clearance.front_m or 0.0, 0.9)
        self.assertAlmostEqual(clearance.left_m or 0.0, 0.6)
        self.assertAlmostEqual(clearance.observed_min_m or 0.0, 0.6)

    def test_identifies_fail_closed_stop_scan(self) -> None:
        self.assertTrue(is_fail_closed_stop_scan([0.12, 0.12, 0.12000001], range_min=0.12))
        self.assertFalse(is_fail_closed_stop_scan([0.12, math.inf, 0.12], range_min=0.12))
        self.assertFalse(is_fail_closed_stop_scan([0.12, 0.4, 0.12], range_min=0.12))

    def test_executable_motion_uses_drive_deadbands(self) -> None:
        self.assertFalse(
            is_executable_motion(
                0.014,
                0.059,
                linear_deadband_mps=0.015,
                angular_deadband_radps=0.06,
            )
        )
        self.assertTrue(
            is_executable_motion(
                0.015,
                0.0,
                linear_deadband_mps=0.015,
                angular_deadband_radps=0.06,
            )
        )
        self.assertTrue(
            is_executable_motion(
                0.0,
                -0.06,
                linear_deadband_mps=0.015,
                angular_deadband_radps=0.06,
            )
        )

    def test_starts_at_current_pose_as_home_and_moves_forward(self) -> None:
        config = CoverageSweepConfig(segment_distance_m=0.5, min_front_clearance_m=0.8)

        state, linear, angular, reason = update_coverage_sweep(
            CoverageSweepState(),
            pose=SweepPose(1.0, 2.0, 0.25),
            clearance=SectorClearance(front_m=2.0, left_m=1.0, right_m=1.0, observed_min_m=1.0, observed_bin_count=20),
            elapsed_s=0.0,
            config=config,
        )

        self.assertEqual(reason, "forward")
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.home, SweepPose(1.0, 2.0, 0.25))
        self.assertEqual(state.segment_start, SweepPose(1.0, 2.0, 0.25))

    def test_begins_turn_after_segment_distance(self) -> None:
        config = CoverageSweepConfig(segment_distance_m=0.5, turn_on_segment_distance=True, min_turn_clearance_m=0.45)
        state = CoverageSweepState(
            mode="forward",
            home=SweepPose(0.0, 0.0, 0.0),
            segment_start=SweepPose(0.0, 0.0, 0.0),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.55, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=1.2, right_m=0.6, observed_min_m=0.6, observed_bin_count=20),
            elapsed_s=5.0,
            config=config,
        )

        self.assertEqual(reason, "begin_turn")
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)
        self.assertEqual(state.mode, "turn")
        self.assertAlmostEqual(state.target_yaw_rad, math.pi / 2.0)

    def test_begins_turn_when_side_sectors_have_no_returns(self) -> None:
        config = CoverageSweepConfig(segment_distance_m=0.5, turn_on_segment_distance=True, min_turn_clearance_m=0.45)
        state = CoverageSweepState(
            mode="forward",
            home=SweepPose(0.0, 0.0, 0.0),
            segment_start=SweepPose(0.0, 0.0, 0.0),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.55, 0.0, 0.0),
            clearance=SectorClearance(front_m=None, left_m=None, right_m=None, observed_min_m=1.0, observed_bin_count=20),
            elapsed_s=5.0,
            config=config,
        )

        self.assertEqual(reason, "begin_turn")
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        self.assertEqual(state.mode, "turn")

    def test_forward_first_policy_does_not_turn_at_artificial_segment_boundary(self) -> None:
        config = CoverageSweepConfig(segment_distance_m=0.5, turn_on_segment_distance=False, min_turn_clearance_m=0.45)
        state = CoverageSweepState(
            mode="forward",
            home=SweepPose(0.0, 0.0, 0.0),
            segment_start=SweepPose(0.0, 0.0, 0.0),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.75, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=1.2, right_m=0.6, observed_min_m=0.6, observed_bin_count=20),
            elapsed_s=5.0,
            config=config,
        )

        self.assertEqual(reason, "forward")
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "forward")

    def test_blocks_when_no_safe_turn_sector(self) -> None:
        state, linear, angular, reason = update_coverage_sweep(
            CoverageSweepState(mode="forward", segment_start=SweepPose(0.0, 0.0, 0.0), last_x_m=0.0, last_y_m=0.0),
            pose=SweepPose(0.1, 0.0, 0.0),
            clearance=SectorClearance(
                front_m=0.4,
                left_m=0.2,
                right_m=0.3,
                observed_min_m=0.2,
                observed_bin_count=20,
                front_blocked_bin_count=5,
                turn_blocked_bin_count=5,
            ),
            elapsed_s=1.0,
            config=CoverageSweepConfig(min_turn_clearance_m=0.45),
        )

        self.assertEqual(reason, "blocked")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "fault")
        self.assertIn("no safe turn sector", state.fault)

    def test_ignores_single_forward_depth_speckle(self) -> None:
        config = CoverageSweepConfig(min_front_clearance_m=0.8, min_front_obstacle_bins=3)

        clearance = scan_sector_clearance(
            [2.0, 1.8, 0.55, 1.9, 2.1, 1.7, 2.2],
            angle_min=-0.3,
            angle_increment=0.1,
            range_min=0.2,
            range_max=3.0,
            config=config,
        )
        state, linear, angular, reason = update_coverage_sweep(
            CoverageSweepState(mode="forward", segment_start=SweepPose(0.0, 0.0, 0.0), last_x_m=0.0, last_y_m=0.0),
            pose=SweepPose(0.1, 0.0, 0.0),
            clearance=clearance,
            elapsed_s=1.0,
            config=config,
        )

        self.assertEqual(reason, "forward")
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "forward")
        self.assertEqual(clearance.front_blocked_bin_count, 1)

    def test_clustered_forward_obstacle_begins_turn(self) -> None:
        config = CoverageSweepConfig(
            min_front_clearance_m=0.8,
            min_front_obstacle_bins=3,
            min_turn_clearance_m=0.45,
        )

        clearance = scan_sector_clearance(
            [1.0, 1.2, 0.55, 0.58, 0.62, 1.4, 1.6, 1.8, 1.9],
            angle_min=-0.4,
            angle_increment=0.1,
            range_min=0.2,
            range_max=3.0,
            config=config,
        )
        state, linear, angular, reason = update_coverage_sweep(
            CoverageSweepState(mode="forward", segment_start=SweepPose(0.0, 0.0, 0.0), last_x_m=0.0, last_y_m=0.0),
            pose=SweepPose(0.1, 0.0, 0.0),
            clearance=clearance,
            elapsed_s=1.0,
            config=config,
        )

        self.assertEqual(reason, "begin_turn")
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        self.assertEqual(state.mode, "turn")

    def test_turn_timeout_faults_instead_of_spinning_forever(self) -> None:
        config = CoverageSweepConfig(max_turn_duration_s=2.0)
        state = CoverageSweepState(
            mode="turn",
            target_yaw_rad=math.pi / 2.0,
            turn_started_elapsed_s=1.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.0, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=2.0, right_m=2.0, observed_min_m=2.0, observed_bin_count=20),
            elapsed_s=3.5,
            config=config,
        )

        self.assertEqual(reason, "turn_timeout")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "fault")

    def test_turn_motion_does_not_count_as_coverage_distance(self) -> None:
        state = CoverageSweepState(
            mode="turn",
            target_yaw_rad=math.pi / 2.0,
            turn_started_elapsed_s=1.0,
            turn_start_yaw_rad=0.0,
            last_x_m=0.0,
            last_y_m=0.0,
            total_distance_m=0.9,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.2, 0.0, 0.2),
            clearance=SectorClearance(front_m=2.0, left_m=2.0, right_m=2.0, observed_min_m=2.0, observed_bin_count=20),
            elapsed_s=2.0,
            config=CoverageSweepConfig(max_total_distance_m=1.0),
            imu_turn_motion_rad=0.2,
        )

        self.assertEqual(reason, "turning")
        self.assertEqual(linear, 0.0)
        self.assertNotEqual(angular, 0.0)
        self.assertAlmostEqual(state.total_distance_m, 0.9)
        self.assertAlmostEqual(state.turn_distance_m, 0.2)

    def test_turn_completes_early_when_front_sector_is_clear(self) -> None:
        config = CoverageSweepConfig(turn_until_front_clear=True, min_clear_turn_angle_rad=0.25)
        state = CoverageSweepState(
            mode="turn",
            target_yaw_rad=math.pi / 2.0,
            turn_started_elapsed_s=1.0,
            turn_start_yaw_rad=0.0,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.0, 0.0, 0.32),
            clearance=SectorClearance(
                front_m=1.4,
                left_m=0.8,
                right_m=0.7,
                observed_min_m=0.7,
                observed_bin_count=20,
                front_blocked_bin_count=0,
            ),
            elapsed_s=2.0,
            config=config,
            imu_turn_motion_rad=0.32,
        )

        self.assertEqual(reason, "front_clear_turn_complete")
        self.assertEqual(state.mode, "forward")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_turn_continues_until_minimum_clear_turn_angle(self) -> None:
        config = CoverageSweepConfig(turn_until_front_clear=True, min_clear_turn_angle_rad=0.25)
        state = CoverageSweepState(
            mode="turn",
            target_yaw_rad=math.pi / 2.0,
            turn_started_elapsed_s=1.0,
            turn_start_yaw_rad=0.0,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.0, 0.0, 0.12),
            clearance=SectorClearance(
                front_m=1.4,
                left_m=0.8,
                right_m=0.7,
                observed_min_m=0.7,
                observed_bin_count=20,
                front_blocked_bin_count=0,
            ),
            elapsed_s=2.0,
            config=config,
            imu_turn_motion_rad=0.12,
        )

        self.assertEqual(reason, "turning")
        self.assertEqual(state.mode, "turn")
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_turn_no_progress_faults_before_long_spin(self) -> None:
        config = CoverageSweepConfig(
            max_turn_duration_s=14.0,
            min_turn_progress_duration_s=2.0,
            min_turn_progress_yaw_rad=0.08,
            min_turn_progress_imu_rad=0.08,
        )
        state = CoverageSweepState(
            mode="turn",
            target_yaw_rad=math.pi / 2.0,
            turn_started_elapsed_s=1.0,
            turn_start_yaw_rad=0.0,
            turn_start_imu_motion_rad=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.0, 0.0, 0.02),
            clearance=SectorClearance(front_m=2.0, left_m=2.0, right_m=2.0, observed_min_m=2.0, observed_bin_count=20),
            elapsed_s=3.2,
            config=config,
            imu_turn_motion_rad=0.03,
        )

        self.assertEqual(reason, "turn_no_progress")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "fault")
        self.assertIn("no observed progress", state.fault)

    def test_turn_imu_motion_without_vslam_yaw_faults_as_tracking_loss(self) -> None:
        config = CoverageSweepConfig(
            max_turn_duration_s=14.0,
            min_turn_progress_duration_s=2.0,
            min_turn_progress_yaw_rad=0.08,
            min_turn_progress_imu_rad=0.08,
        )
        state = CoverageSweepState(
            mode="turn",
            target_yaw_rad=math.pi / 2.0,
            turn_started_elapsed_s=1.0,
            turn_start_yaw_rad=0.0,
            turn_start_imu_motion_rad=0.1,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.0, 0.0, 0.02),
            clearance=SectorClearance(front_m=2.0, left_m=2.0, right_m=2.0, observed_min_m=2.0, observed_bin_count=20),
            elapsed_s=3.2,
            config=config,
            imu_turn_motion_rad=0.25,
        )

        self.assertEqual(reason, "vslam_turn_not_tracking")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "fault")
        self.assertIn("VSLAM yaw did not track", state.fault)

    def test_repeated_short_forward_turns_begin_bounded_escape_reverse(self) -> None:
        config = CoverageSweepConfig(
            escape_after_short_turns=3,
            escape_short_forward_distance_m=0.35,
            escape_reverse_distance_m=0.35,
            escape_reverse_mps=0.035,
        )
        state = CoverageSweepState(
            mode="forward",
            segment_start=SweepPose(0.0, 0.0, 0.0),
            segments_completed=2,
            short_forward_turns=2,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.10, 0.0, 0.0),
            clearance=SectorClearance(
                front_m=0.45,
                left_m=1.2,
                right_m=0.8,
                observed_min_m=0.8,
                observed_bin_count=20,
                front_blocked_bin_count=5,
            ),
            elapsed_s=8.0,
            config=config,
        )

        self.assertEqual(reason, "begin_escape_reverse")
        self.assertEqual(state.mode, "escape_reverse")
        self.assertEqual(state.escape_start, SweepPose(0.10, 0.0, 0.0))
        self.assertAlmostEqual(state.escape_started_elapsed_s, 8.0)
        self.assertLess(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_long_forward_segment_resets_short_turn_counter(self) -> None:
        config = CoverageSweepConfig(
            escape_after_short_turns=3,
            escape_short_forward_distance_m=0.35,
        )
        state = CoverageSweepState(
            mode="forward",
            segment_start=SweepPose(0.0, 0.0, 0.0),
            segments_completed=2,
            short_forward_turns=2,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.50, 0.0, 0.0),
            clearance=SectorClearance(
                front_m=0.45,
                left_m=1.2,
                right_m=0.8,
                observed_min_m=0.8,
                observed_bin_count=20,
                front_blocked_bin_count=5,
            ),
            elapsed_s=8.0,
            config=config,
        )

        self.assertEqual(reason, "begin_turn")
        self.assertEqual(state.mode, "turn")
        self.assertEqual(state.short_forward_turns, 0)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_escape_reverse_completes_into_clearer_turn_sector(self) -> None:
        config = CoverageSweepConfig(escape_reverse_distance_m=0.35)
        state = CoverageSweepState(
            mode="escape_reverse",
            escape_start=SweepPose(0.0, 0.0, 0.0),
            escape_started_elapsed_s=1.0,
            turn_direction=-1,
            short_forward_turns=3,
            total_distance_m=1.2,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(-0.36, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=0.5, right_m=1.1, observed_min_m=0.5, observed_bin_count=20),
            elapsed_s=5.0,
            config=config,
        )

        self.assertEqual(reason, "escape_reverse_complete")
        self.assertEqual(state.mode, "turn")
        self.assertIsNone(state.escape_start)
        self.assertEqual(state.escape_started_elapsed_s, 0.0)
        self.assertEqual(state.short_forward_turns, 0)
        self.assertEqual(state.escape_recovery_cycles, 1)
        self.assertAlmostEqual(state.total_distance_m, 1.2)
        self.assertAlmostEqual(state.turn_distance_m, 0.36)
        self.assertEqual(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_escape_reverse_reselects_clearer_turn_sector_after_backing_out(self) -> None:
        config = CoverageSweepConfig(escape_reverse_distance_m=0.35)
        state = CoverageSweepState(
            mode="escape_reverse",
            escape_start=SweepPose(0.0, 0.0, 0.0),
            escape_started_elapsed_s=1.0,
            turn_direction=-1,
            short_forward_turns=3,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(-0.36, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=1.2, right_m=0.5, observed_min_m=0.5, observed_bin_count=20),
            elapsed_s=5.0,
            config=config,
        )

        self.assertEqual(reason, "escape_reverse_complete")
        self.assertEqual(state.mode, "turn")
        self.assertEqual(state.escape_recovery_cycles, 1)
        self.assertEqual(linear, 0.0)
        self.assertGreater(angular, 0.0)

    def test_repeated_escape_recovery_without_forward_progress_begins_backtrack(self) -> None:
        config = CoverageSweepConfig(
            escape_after_short_turns=3,
            escape_short_forward_distance_m=0.35,
            max_escape_recovery_cycles=2,
        )
        state = CoverageSweepState(
            mode="forward",
            segment_start=SweepPose(0.0, 0.0, 0.0),
            segments_completed=4,
            short_forward_turns=2,
            escape_recovery_cycles=2,
            breadcrumbs=(SweepPose(-0.8, 0.0, 0.0), SweepPose(-0.4, 0.0, 0.0), SweepPose(0.0, 0.0, 0.0)),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.10, 0.0, 0.0),
            clearance=SectorClearance(
                front_m=0.45,
                left_m=1.2,
                right_m=0.8,
                observed_min_m=0.8,
                observed_bin_count=20,
                front_blocked_bin_count=5,
            ),
            elapsed_s=18.0,
            config=config,
        )

        self.assertEqual(reason, "begin_backtrack")
        self.assertEqual(state.mode, "backtrack_reverse")
        self.assertLess(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_backtrack_completion_turns_toward_clearer_side(self) -> None:
        config = CoverageSweepConfig(backtrack_distance_m=0.5)
        state = CoverageSweepState(
            mode="backtrack_reverse",
            backtrack_start=SweepPose(0.0, 0.0, 0.0),
            backtrack_started_elapsed_s=4.0,
            breadcrumbs=(SweepPose(-0.8, 0.0, 0.0), SweepPose(-0.4, 0.0, 0.0), SweepPose(0.0, 0.0, 0.0)),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(-0.55, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=0.5, right_m=1.3, observed_min_m=0.5, observed_bin_count=20),
            elapsed_s=12.0,
            config=config,
        )

        self.assertEqual(reason, "backtrack_complete")
        self.assertEqual(state.mode, "turn")
        self.assertEqual(state.escape_recovery_cycles, 0)
        self.assertEqual(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_backtrack_without_clear_turn_sector_ends_cleanly(self) -> None:
        config = CoverageSweepConfig(backtrack_distance_m=0.5, min_turn_clearance_m=0.45)
        state = CoverageSweepState(
            mode="backtrack_reverse",
            backtrack_start=SweepPose(0.0, 0.0, 0.0),
            backtrack_started_elapsed_s=4.0,
            breadcrumbs=(SweepPose(-0.8, 0.0, 0.0), SweepPose(-0.4, 0.0, 0.0), SweepPose(0.0, 0.0, 0.0)),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(-0.55, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=0.3, right_m=0.4, observed_min_m=0.3, observed_bin_count=20),
            elapsed_s=12.0,
            config=config,
        )

        self.assertEqual(reason, "backtrack_complete_no_turn_sector")
        self.assertEqual(state.mode, "done")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_escape_reverse_times_out_instead_of_reversing_forever(self) -> None:
        config = CoverageSweepConfig(escape_reverse_timeout_s=2.0)
        state = CoverageSweepState(
            mode="escape_reverse",
            escape_start=SweepPose(0.0, 0.0, 0.0),
            escape_started_elapsed_s=1.0,
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(-0.02, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=1.2, right_m=1.1, observed_min_m=1.1, observed_bin_count=20),
            elapsed_s=3.5,
            config=config,
        )

        self.assertEqual(reason, "escape_reverse_timeout")
        self.assertEqual(state.mode, "fault")
        self.assertIn("escape reverse timeout", state.fault)
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)

    def test_finishes_on_distance_cap(self) -> None:
        state = CoverageSweepState(mode="forward", segment_start=SweepPose(0.0, 0.0, 0.0), total_distance_m=0.99, last_x_m=0.0, last_y_m=0.0)

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.02, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=1.0, right_m=1.0, observed_min_m=1.0, observed_bin_count=20),
            elapsed_s=1.0,
            config=CoverageSweepConfig(max_total_distance_m=1.0),
        )

        self.assertEqual(reason, "distance_cap")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "done")

    def test_finishes_cleanly_on_duration_cap(self) -> None:
        state = CoverageSweepState(mode="forward", segment_start=SweepPose(0.0, 0.0, 0.0), last_x_m=0.0, last_y_m=0.0)

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.02, 0.0, 0.0),
            clearance=SectorClearance(front_m=2.0, left_m=1.0, right_m=1.0, observed_min_m=1.0, observed_bin_count=20),
            elapsed_s=11.0,
            config=CoverageSweepConfig(max_duration_s=10.0),
        )

        self.assertEqual(reason, "duration_cap")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "done")
        self.assertEqual(state.fault, "")

    def test_open_floor_with_no_obstacle_height_returns_can_move(self) -> None:
        config = CoverageSweepConfig()
        state = CoverageSweepState(
            mode="forward",
            home=SweepPose(0.0, 0.0, 0.0),
            segment_start=SweepPose(0.0, 0.0, 0.0),
            last_x_m=0.0,
            last_y_m=0.0,
        )

        state, linear, angular, reason = update_coverage_sweep(
            state,
            pose=SweepPose(0.1, 0.0, 0.0),
            clearance=SectorClearance(front_m=None, left_m=None, right_m=None, observed_min_m=None, observed_bin_count=0),
            elapsed_s=1.0,
            config=config,
        )

        self.assertEqual(reason, "forward")
        self.assertGreater(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertEqual(state.mode, "forward")
