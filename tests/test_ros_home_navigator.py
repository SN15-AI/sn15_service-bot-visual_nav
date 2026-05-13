from pathlib import Path
from unittest import TestCase

from sn15_bringup.home_navigator import (
    local_pose_alignment_command,
    normalize_angle,
    should_use_local_yaw_alignment,
    yaw_alignment_command,
)


class HomeNavigatorCoreTests(TestCase):
    def test_near_home_pose_uses_local_yaw_alignment(self) -> None:
        self.assertTrue(
            should_use_local_yaw_alignment(
                1.51,
                2.28,
                1.63,
                2.54,
                xy_tolerance_m=0.40,
            )
        )
        self.assertFalse(
            should_use_local_yaw_alignment(
                1.0,
                1.0,
                1.63,
                2.54,
                xy_tolerance_m=0.40,
            )
        )

    def test_yaw_alignment_command_is_bounded_and_has_tolerance(self) -> None:
        self.assertEqual(
            yaw_alignment_command(
                0.03,
                yaw_tolerance_rad=0.08,
                max_angular_radps=0.12,
                min_angular_radps=0.04,
            ),
            0.0,
        )
        self.assertEqual(
            yaw_alignment_command(
                -1.68,
                yaw_tolerance_rad=0.08,
                max_angular_radps=0.12,
                min_angular_radps=0.04,
            ),
            -0.12,
        )
        self.assertEqual(
            yaw_alignment_command(
                0.09,
                yaw_tolerance_rad=0.08,
                max_angular_radps=0.12,
                min_angular_radps=0.04,
            ),
            0.09,
        )

    def test_normalize_angle_wraps_to_shortest_rotation(self) -> None:
        self.assertAlmostEqual(normalize_angle(3.5), -2.7831853071795862)
        self.assertAlmostEqual(normalize_angle(-3.5), 2.7831853071795862)

    def test_local_pose_alignment_drives_to_home_before_final_yaw(self) -> None:
        linear, angular, phase, distance, phase_error, final_yaw_error = local_pose_alignment_command(
            1.20,
            2.33,
            0.01,
            1.63,
            2.54,
            0.0,
            xy_tolerance_m=0.08,
            yaw_tolerance_rad=0.08,
            heading_gate_rad=0.35,
            rotate_only_heading_rad=1.20,
            max_linear_mps=0.08,
            min_linear_mps=0.025,
            max_angular_radps=0.12,
            min_angular_radps=0.04,
        )
        self.assertEqual(phase, "drive_to_home")
        self.assertGreater(linear, 0.0)
        self.assertGreater(angular, 0.0)
        self.assertLessEqual(angular, 0.12)
        self.assertGreater(distance, 0.08)
        self.assertAlmostEqual(final_yaw_error, -0.01)
        self.assertGreater(phase_error, 0.35)

    def test_local_pose_alignment_limits_linear_speed_by_arc_curvature(self) -> None:
        linear, angular, phase, distance, phase_error, _ = local_pose_alignment_command(
            1.570,
            2.167,
            0.904,
            1.6335757370800308,
            2.543245222749916,
            0.0007432035058614582,
            xy_tolerance_m=0.08,
            yaw_tolerance_rad=0.08,
            heading_gate_rad=0.35,
            rotate_only_heading_rad=1.20,
            max_linear_mps=0.08,
            min_linear_mps=0.025,
            max_angular_radps=0.12,
            min_angular_radps=0.04,
        )
        self.assertEqual(phase, "drive_to_home")
        self.assertGreater(distance, 0.08)
        self.assertGreater(phase_error, 0.35)
        self.assertGreater(linear, 0.025)
        self.assertLess(linear, 0.08)
        self.assertAlmostEqual(angular, 0.12)

    def test_local_pose_alignment_creeps_forward_when_heading_is_good(self) -> None:
        linear, angular, phase, distance, _, _ = local_pose_alignment_command(
            1.20,
            2.33,
            0.45,
            1.63,
            2.54,
            0.0,
            xy_tolerance_m=0.08,
            yaw_tolerance_rad=0.08,
            heading_gate_rad=0.35,
            rotate_only_heading_rad=1.20,
            max_linear_mps=0.08,
            min_linear_mps=0.025,
            max_angular_radps=0.12,
            min_angular_radps=0.04,
        )
        self.assertEqual(phase, "drive_to_home")
        self.assertGreater(linear, 0.0)
        self.assertLessEqual(linear, 0.08)
        self.assertLess(abs(angular), 0.12 + 1e-9)
        self.assertGreater(distance, 0.08)

    def test_local_pose_alignment_finishes_only_after_xy_and_yaw_are_inside_tolerance(self) -> None:
        linear, angular, phase, distance, _, _ = local_pose_alignment_command(
            1.61,
            2.52,
            0.02,
            1.63,
            2.54,
            0.0,
            xy_tolerance_m=0.08,
            yaw_tolerance_rad=0.08,
            heading_gate_rad=0.35,
            rotate_only_heading_rad=1.20,
            max_linear_mps=0.08,
            min_linear_mps=0.025,
            max_angular_radps=0.12,
            min_angular_radps=0.04,
        )
        self.assertEqual(phase, "final_yaw")
        self.assertEqual(linear, 0.0)
        self.assertEqual(angular, 0.0)
        self.assertLessEqual(distance, 0.08)

    def test_local_pose_alignment_rotates_only_for_large_heading_error(self) -> None:
        linear, angular, phase, distance, phase_error, _ = local_pose_alignment_command(
            1.20,
            2.33,
            3.0,
            1.63,
            2.54,
            0.0,
            xy_tolerance_m=0.08,
            yaw_tolerance_rad=0.08,
            heading_gate_rad=0.35,
            rotate_only_heading_rad=1.20,
            max_linear_mps=0.08,
            min_linear_mps=0.025,
            max_angular_radps=0.12,
            min_angular_radps=0.04,
        )
        self.assertEqual(phase, "turn_to_home")
        self.assertEqual(linear, 0.0)
        self.assertLess(angular, 0.0)
        self.assertGreater(distance, 0.08)
        self.assertGreater(abs(phase_error), 1.20)


class HomeNavigatorNav2ConfigTests(TestCase):
    repo_root = Path(__file__).resolve().parents[1]

    def test_go_home_uses_nav2_goal_checker_selector(self) -> None:
        tree = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/behavior_trees/sn15_replanning_with_backtrack.xml"
        ).read_text(encoding="utf-8")
        self.assertIn("GoalCheckerSelector", tree)
        self.assertIn('default_goal_checker="goal_checker"', tree)
        self.assertIn('topic_name="goal_checker_selector"', tree)
        self.assertIn('goal_checker_id="{selected_goal_checker}"', tree)

    def test_precise_home_goal_checker_is_tighter_and_not_stateful(self) -> None:
        params = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/config/nav2_params.yaml"
        ).read_text(encoding="utf-8")
        self.assertIn("goal_checker_plugins: [goal_checker, precise_home_goal_checker]", params)
        self.assertIn("precise_home_goal_checker:", params)
        self.assertIn("plugin: nav2_controller::StoppedGoalChecker", params)
        self.assertIn("xy_goal_tolerance: 0.05", params)
        self.assertIn("yaw_goal_tolerance: 0.04", params)
        self.assertIn("stateful: false", params)
