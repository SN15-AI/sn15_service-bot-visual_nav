from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.mission_core import (
    MISSION_CONFIRM,
    Costmap2D,
    Pose2DGoal,
    RectangularFootprint,
    explain_corridor_clearance,
    first_forward_corridor_blockage,
    is_forward_corridor_clear,
    is_footprint_pose_clear,
    RoundTripMissionConfig,
    is_costmap_pose_clear,
    mission_waypoints,
    select_corridor_clear_forward_goal,
    select_clear_forward_goal,
    yaw_to_quaternion_z_w,
)


class RoundTripMissionCoreTests(TestCase):
    def test_enabled_mission_requires_confirmation_token(self) -> None:
        with self.assertRaisesRegex(ValueError, "mission_confirm"):
            RoundTripMissionConfig(enabled=True).validate()

        RoundTripMissionConfig(enabled=True, mission_confirm=MISSION_CONFIRM).validate()

    def test_waypoints_are_goal_then_home(self) -> None:
        config = RoundTripMissionConfig(
            home=Pose2DGoal(0.0, 0.0, 0.0),
            goal=Pose2DGoal(1.0, 2.0, 0.5),
        )

        self.assertEqual(mission_waypoints(config), (config.goal, config.home))

    def test_yaw_to_quaternion_for_zero_yaw(self) -> None:
        qz, qw = yaw_to_quaternion_z_w(0.0)

        self.assertEqual(qz, 0.0)
        self.assertEqual(qw, 1.0)

    def test_costmap_pose_clear_rejects_lethal_and_unknown_cells(self) -> None:
        costmap = Costmap2D(width=4, height=4, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=(0, 0, 0, 0, 0, 254, 0, 0, 0, 0, -1, 0, 0, 0, 0, 0))

        self.assertFalse(is_costmap_pose_clear(costmap, Pose2DGoal(0.15, 0.15), 0.0, 253, allow_unknown=False))
        self.assertFalse(is_costmap_pose_clear(costmap, Pose2DGoal(0.25, 0.25), 0.0, 253, allow_unknown=False))
        self.assertTrue(is_costmap_pose_clear(costmap, Pose2DGoal(0.25, 0.25), 0.0, 253, allow_unknown=True))

    def test_select_clear_forward_goal_steps_back_from_blocked_target(self) -> None:
        data = [0] * 100
        data[5 * 10 + 8] = 254
        costmap = Costmap2D(width=10, height=10, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=tuple(data))

        goal = select_clear_forward_goal(
            costmap,
            Pose2DGoal(0.2, 0.5, 0.0),
            desired_distance_m=0.6,
            min_distance_m=0.2,
            search_step_m=0.1,
            sample_radius_m=0.0,
            lethal_cost_threshold=253,
            allow_unknown=False,
        )

        self.assertEqual(goal, Pose2DGoal(0.7, 0.5, 0.0))

    def test_footprint_pose_clear_rejects_lethal_cell_under_body(self) -> None:
        data = [0] * 100
        data[5 * 10 + 5] = 254
        costmap = Costmap2D(width=10, height=10, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=tuple(data))

        self.assertFalse(
            is_footprint_pose_clear(
                costmap,
                Pose2DGoal(0.55, 0.55, 0.0),
                RectangularFootprint(half_length_m=0.12, half_width_m=0.12),
                lethal_cost_threshold=253,
                allow_unknown=False,
            )
        )

    def test_corridor_clear_rejects_obstacle_between_start_and_goal(self) -> None:
        data = [0] * 100
        data[5 * 10 + 5] = 254
        costmap = Costmap2D(width=10, height=10, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=tuple(data))

        self.assertFalse(
            is_forward_corridor_clear(
                costmap,
                Pose2DGoal(0.2, 0.5, 0.0),
                distance_m=0.5,
                corridor_step_m=0.1,
                footprint=RectangularFootprint(half_length_m=0.05, half_width_m=0.05),
                lethal_cost_threshold=253,
                allow_unknown=False,
            )
        )

    def test_corridor_selector_uses_farthest_body_clear_goal(self) -> None:
        data = [0] * 100
        data[5 * 10 + 7] = 254
        costmap = Costmap2D(width=10, height=10, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=tuple(data))

        goal = select_corridor_clear_forward_goal(
            costmaps=(costmap,),
            home=Pose2DGoal(0.2, 0.5, 0.0),
            desired_distance_m=0.6,
            min_distance_m=0.2,
            search_step_m=0.1,
            corridor_step_m=0.1,
            footprint=RectangularFootprint(half_length_m=0.05, half_width_m=0.05),
            lethal_cost_threshold=253,
            allow_unknown=False,
        )

        self.assertIsNotNone(goal)
        assert goal is not None
        self.assertAlmostEqual(goal.x_m, 0.6)
        self.assertAlmostEqual(goal.y_m, 0.5)
        self.assertAlmostEqual(goal.yaw_rad, 0.0)

    def test_corridor_diagnostic_identifies_blocking_cell(self) -> None:
        data = [0] * 100
        data[5 * 10 + 7] = 254
        costmap = Costmap2D(width=10, height=10, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=tuple(data))
        footprint = RectangularFootprint(half_length_m=0.05, half_width_m=0.05)

        report = explain_corridor_clearance(
            costmaps=(costmap,),
            home=Pose2DGoal(0.2, 0.5, 0.0),
            desired_distance_m=0.6,
            min_distance_m=0.2,
            search_step_m=0.1,
            corridor_step_m=0.1,
            footprint=footprint,
            lethal_cost_threshold=253,
            allow_unknown=False,
        )

        self.assertIsNotNone(report.selected_goal)
        self.assertEqual(report.evaluations[0].distance_m, 0.6)
        self.assertFalse(report.evaluations[0].clear)
        failure = report.evaluations[0].failures[0]
        self.assertEqual(failure.costmap_index, 0)
        self.assertEqual(failure.cell_x, 7)
        self.assertEqual(failure.cell_y, 5)
        self.assertEqual(failure.cell_value, 254)
        self.assertIn("lethal", failure.reason)

    def test_first_corridor_blockage_reports_outside_costmap(self) -> None:
        costmap = Costmap2D(width=4, height=4, resolution_m=0.1, origin_x_m=0.0, origin_y_m=0.0, data=tuple([0] * 16))

        failure = first_forward_corridor_blockage(
            costmap,
            costmap_index=1,
            home=Pose2DGoal(0.35, 0.2, 0.0),
            distance_m=0.1,
            corridor_step_m=0.1,
            footprint=RectangularFootprint(half_length_m=0.08, half_width_m=0.08),
            lethal_cost_threshold=253,
            allow_unknown=False,
        )

        self.assertIsNotNone(failure)
        assert failure is not None
        self.assertEqual(failure.costmap_index, 1)
        self.assertIn("outside costmap", failure.reason)
