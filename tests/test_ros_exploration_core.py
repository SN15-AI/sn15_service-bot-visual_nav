from __future__ import annotations

from unittest import TestCase

from sn15_bringup.exploration_core import ExplorationConfig, select_exploration_goal, select_exploration_goals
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
        self.assertGreaterEqual(len(plan.candidate_goals), 1)
        self.assertEqual(plan.candidate_goals[0], plan.goal)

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

    def test_uses_escape_goal_when_tight_known_pocket_blocks_strict_footprint(self) -> None:
        costmap = _costmap(
            [
                [255, 255, 255, 255, 255, 255, 255],
                [255, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 255],
                [255, 255, 255, 255, 255, 255, 255],
            ],
            resolution=0.10,
        )

        plan = select_exploration_goal(
            costmap,
            Pose2DGoal(0.25, 0.15, 0.0),
            ExplorationConfig(
                min_goal_distance_m=0.35,
                escape_min_goal_distance_m=0.10,
                max_goal_distance_m=1.0,
                frontier_min_cluster_cells=2,
                footprint=RectangularFootprint(0.30, 0.225, 0.0),
            ),
        )

        self.assertEqual(plan.reason, "escape_fallback_goal")
        self.assertIsNotNone(plan.goal)
        assert plan.goal is not None
        self.assertEqual(plan.goal.mode, "escape")

    def test_failed_goal_history_does_not_change_exploration_goal_selection(self) -> None:
        costmap = _costmap([[0 for _ in range(9)] for _ in range(5)], resolution=0.25)
        robot = Pose2DGoal(0.25, 0.50, 0.0)

        first = select_exploration_goal(
            costmap,
            robot,
            ExplorationConfig(
                min_goal_distance_m=0.50,
                max_goal_distance_m=2.0,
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
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )

        self.assertIsNotNone(second.goal)
        assert second.goal is not None
        self.assertEqual(second.goal.pose, first.goal.pose)

    def test_prefers_forward_frontier_over_larger_rear_frontier(self) -> None:
        costmap = _costmap(
            [
                [255, 255, 255, 255, 255, 255, 255, 255, 255],
                [255, 0, 0, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 0, 0, 255],
                [255, 255, 255, 255, 255, 255, 255, 255, 255],
            ],
            resolution=0.25,
        )

        plan = select_exploration_goal(
            costmap,
            Pose2DGoal(1.0, 0.5, 0.0),
            ExplorationConfig(
                min_goal_distance_m=0.25,
                max_goal_distance_m=2.0,
                frontier_min_cluster_cells=2,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )

        self.assertIsNotNone(plan.goal)
        assert plan.goal is not None
        self.assertGreater(plan.goal.pose.x_m, 1.0)

    def test_returns_ranked_candidates_for_nav2_prevalidation(self) -> None:
        costmap = _costmap(
            [
                [255, 255, 255, 255, 255, 255, 255, 255, 255],
                [255, 0, 0, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 0, 0, 255],
                [255, 0, 0, 0, 0, 0, 0, 0, 255],
                [255, 255, 255, 255, 255, 255, 255, 255, 255],
            ],
            resolution=0.25,
        )

        plan = select_exploration_goals(
            costmap,
            Pose2DGoal(1.0, 0.5, 0.0),
            ExplorationConfig(
                min_goal_distance_m=0.25,
                max_goal_distance_m=2.0,
                frontier_min_cluster_cells=2,
                max_candidate_goals=3,
                footprint=RectangularFootprint(0.05, 0.05, 0.0),
            ),
        )

        self.assertIsNotNone(plan.goal)
        self.assertGreaterEqual(len(plan.candidate_goals), 2)
        self.assertLessEqual(len(plan.candidate_goals), 3)
        scores = [goal.score for goal in plan.candidate_goals]
        self.assertEqual(scores, sorted(scores, reverse=True))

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
