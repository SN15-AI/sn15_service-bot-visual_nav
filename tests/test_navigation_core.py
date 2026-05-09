from math import isclose
from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sn15_navigation import (
    AStarPlanner,
    OccupancyGrid,
    Point2D,
    Pose2D,
    PurePursuitController,
    SafetyEnvelope,
    VelocityCommand,
)
from sn15_navigation.occupancy_grid import GridCell, OCCUPIED


class NavigationCoreTests(TestCase):
    def test_inflation_expands_obstacles_by_radius(self) -> None:
        grid = OccupancyGrid(width=7, height=7, resolution_m=0.1)
        grid.set(GridCell(3, 3), OCCUPIED)

        inflated = grid.inflated(radius_m=0.21)

        self.assertEqual(inflated.get(GridCell(3, 3)), OCCUPIED)
        self.assertEqual(inflated.get(GridCell(3, 5)), OCCUPIED)
        self.assertEqual(inflated.get(GridCell(0, 0)), 0)

    def test_astar_routes_through_gap(self) -> None:
        grid = OccupancyGrid(width=8, height=6, resolution_m=1.0)
        for row in range(6):
            if row != 2:
                grid.set(GridCell(row, 3), OCCUPIED)

        path = AStarPlanner().plan(grid, Point2D(0.5, 2.5), Point2D(7.5, 2.5))

        self.assertEqual(path[0], Point2D(0.5, 2.5))
        self.assertEqual(path[-1], Point2D(7.5, 2.5))
        self.assertIn(Point2D(3.5, 2.5), path)

    def test_pure_pursuit_stops_at_goal(self) -> None:
        controller = PurePursuitController(
            lookahead_m=0.5,
            max_linear_mps=0.6,
            max_angular_radps=1.0,
            goal_tolerance_m=0.2,
        )

        command = controller.compute(Pose2D(0.95, 0.0, 0.0), [Point2D(1.0, 0.0)])

        self.assertEqual(command, VelocityCommand(0.0, 0.0))

    def test_pure_pursuit_commands_forward_motion(self) -> None:
        controller = PurePursuitController(
            lookahead_m=0.5,
            max_linear_mps=0.6,
            max_angular_radps=1.0,
            goal_tolerance_m=0.05,
        )

        command = controller.compute(Pose2D(0.0, 0.0, 0.0), [Point2D(1.0, 0.0)])

        self.assertGreater(command.linear_mps, 0.0)
        self.assertTrue(isclose(command.angular_radps, 0.0, abs_tol=1e-9))

    def test_safety_envelope_stops_without_obstacle_distance(self) -> None:
        envelope = SafetyEnvelope(hard_stop_distance_m=0.4, slow_distance_m=1.2)

        command = envelope.limit(VelocityCommand(0.5, 0.1), nearest_obstacle_m=None)

        self.assertEqual(command, VelocityCommand(0.0, 0.0))

    def test_safety_envelope_scales_near_obstacle(self) -> None:
        envelope = SafetyEnvelope(hard_stop_distance_m=0.4, slow_distance_m=1.2)

        command = envelope.limit(VelocityCommand(0.8, 0.2), nearest_obstacle_m=0.8)

        self.assertTrue(isclose(command.linear_mps, 0.4))
        self.assertTrue(isclose(command.angular_radps, 0.2))
