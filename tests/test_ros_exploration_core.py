from __future__ import annotations

from unittest import TestCase

from sn15_bringup.exploration_core import ExplorationConfig, select_exploration_goal
from sn15_bringup.mission_core import Costmap2D, Pose2DGoal, RectangularFootprint


class ExplorationCoreTests(TestCase):
    def test_selects_reachable_frontier_goal_adjacent_to_unknown(self) -> None:
        costmap = _costmap(
            [
                [255, 255, 255, 255, 255, 255, 255],
                [255, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 255],
                [255, 255, 255, 255, 255, 255, 255],
            ],
            resolution=0.25,
        )

        plan = select_exploration_goal(
            costmap,
            Pose2DGoal(0.75, 0.50, 0.0),
            ExplorationConfig(
                min_goal_distance_m=0.25,
                max_goal_distance_m=2.0,
                frontier_min_cluster_cells=2,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )

        self.assertEqual(plan.reason, "frontier_goal")
        self.assertIsNotNone(plan.goal)
        assert plan.goal is not None
        self.assertEqual(plan.goal.mode, "frontier")
        self.assertGreaterEqual(plan.frontier_cells, 2)

    def test_rejects_unreachable_frontier_behind_obstacle_wall(self) -> None:
        costmap = _costmap(
            [
                [255, 255, 255, 255, 255, 255, 255],
                [255, 0, 0, 253, 0, 0, 255],
                [255, 0, 0, 253, 0, 0, 255],
                [255, 0, 0, 253, 0, 0, 255],
                [255, 255, 255, 255, 255, 255, 255],
            ],
            resolution=0.25,
        )

        plan = select_exploration_goal(
            costmap,
            Pose2DGoal(0.35, 0.50, 0.0),
            ExplorationConfig(
                min_goal_distance_m=0.20,
                max_goal_distance_m=2.0,
                frontier_min_cluster_cells=2,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )

        self.assertIsNotNone(plan.goal)
        assert plan.goal is not None
        self.assertLess(plan.goal.pose.x_m, 0.75)

    def test_falls_back_to_farthest_reachable_coverage_goal_without_unknown(self) -> None:
        costmap = _costmap([[0 for _ in range(8)] for _ in range(5)], resolution=0.25)

        plan = select_exploration_goal(
            costmap,
            Pose2DGoal(0.25, 0.50, 0.0),
            ExplorationConfig(
                min_goal_distance_m=0.50,
                max_goal_distance_m=2.0,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )

        self.assertEqual(plan.reason, "coverage_fallback_goal")
        self.assertIsNotNone(plan.goal)
        assert plan.goal is not None
        self.assertEqual(plan.goal.mode, "coverage")
        self.assertGreater(plan.goal.distance_m, 1.0)

    def test_blacklists_failed_goal_area_and_selects_alternative(self) -> None:
        costmap = _costmap([[0 for _ in range(9)] for _ in range(5)], resolution=0.25)
        robot = Pose2DGoal(0.25, 0.50, 0.0)

        first = select_exploration_goal(
            costmap,
            robot,
            ExplorationConfig(
                min_goal_distance_m=0.50,
                max_goal_distance_m=2.0,
                failed_goal_radius_m=0.40,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )
        self.assertIsNotNone(first.goal)
        assert first.goal is not None

        second = select_exploration_goal(
            costmap,
            robot,
            ExplorationConfig(
                min_goal_distance_m=0.50,
                max_goal_distance_m=2.0,
                failed_goal_radius_m=0.40,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
            failed_goals=(first.goal.pose,),
        )

        self.assertIsNotNone(second.goal)
        assert second.goal is not None
        self.assertGreater(abs(second.goal.pose.x_m - first.goal.pose.x_m) + abs(second.goal.pose.y_m - first.goal.pose.y_m), 0.2)

    def test_reports_no_goal_when_robot_not_near_traversable_space(self) -> None:
        costmap = _costmap([[255 for _ in range(5)] for _ in range(5)], resolution=0.25)

        plan = select_exploration_goal(costmap, Pose2DGoal(0.5, 0.5, 0.0), ExplorationConfig())

        self.assertIsNone(plan.goal)
        self.assertIn("robot is not on or near traversable", plan.reason)


def _costmap(rows: list[list[int]], *, resolution: float) -> Costmap2D:
    height = len(rows)
    width = len(rows[0])
    return Costmap2D(
        width=width,
        height=height,
        resolution_m=resolution,
        origin_x_m=0.0,
        origin_y_m=0.0,
        data=tuple(value for row in rows for value in row),
    )
