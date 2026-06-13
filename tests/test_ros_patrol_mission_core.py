from pathlib import Path
from unittest import TestCase

from sn15_patrol.patrol_mission_core import (
    PATROL_CONFIRM,
    PatrolMissionConfig,
    load_patrol_route,
    parse_patrol_route,
    parse_patrol_text,
)


class PatrolMissionCoreTests(TestCase):
    def test_parse_patrol_route_accepts_xy_and_degrees(self) -> None:
        route = parse_patrol_route(
            {
                "frame_id": "map",
                "loop": True,
                "waypoints": [
                    {"name": "home", "x": 0.0, "y": 0.0, "yaw_deg": 0.0},
                    {"name": "kitchen", "x": 1.2, "y": -0.4, "yaw_deg": 90.0},
                ],
            }
        )

        self.assertEqual(route.frame_id, "map")
        self.assertTrue(route.loop)
        self.assertEqual(route.waypoints[1].name, "kitchen")
        self.assertAlmostEqual(route.waypoints[1].yaw_rad, 1.57079632679, places=6)

    def test_parse_simple_patrol_text_accepts_xy_lines(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=true

            0.0 0.0
            0.8 0.0
            kitchen 0.8 0.8 1.57
            """
        )

        self.assertEqual(route.frame_id, "map")
        self.assertTrue(route.loop)
        self.assertEqual(route.waypoints[0].name, "point_1")
        self.assertEqual(route.waypoints[2].name, "kitchen")
        self.assertAlmostEqual(route.waypoints[2].yaw_rad, 1.57)

    def test_parse_patrol_route_requires_two_points(self) -> None:
        with self.assertRaisesRegex(ValueError, "at least two"):
            parse_patrol_route({"waypoints": [{"x_m": 0.0, "y_m": 0.0}]})

    def test_load_default_patrol_file(self) -> None:
        path = (
            Path(__file__).resolve().parents[1]
            / "ros2_ws"
            / "src"
            / "sn15_patrol"
            / "patrol_points"
            / "default_patrol.txt"
        )
        route = load_patrol_route(path)

        self.assertGreaterEqual(len(route.waypoints), 2)
        self.assertEqual(route.frame_id, "map")

    def test_enabled_config_requires_confirm_token(self) -> None:
        with self.assertRaisesRegex(ValueError, "SN15_PATROL"):
            PatrolMissionConfig(enabled=True, patrol_confirm="", points_path="points.json").validate()

        PatrolMissionConfig(enabled=True, patrol_confirm=PATROL_CONFIRM, points_path="points.json").validate()
