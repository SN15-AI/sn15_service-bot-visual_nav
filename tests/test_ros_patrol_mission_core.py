from pathlib import Path
from unittest import TestCase

from sn15_patrol.patrol_mission_core import (
    PATROL_CONFIRM,
    PATROL_MODE_RETURN_HOME,
    PATROL_MODE_TABLE_COUNTER,
    PatrolMissionConfig,
    load_patrol_route,
    parse_patrol_route,
    parse_patrol_text,
    table_counter_trip_waypoints,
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

    def test_return_home_text_expands_between_destinations(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=true
            mode=return_home
            home=kitchen

            kitchen 1.71 0.84 0.0
            table 6.15 0.328 0.0
            counter 3.02 4.23 0.0
            """
        )

        self.assertEqual(route.mode, PATROL_MODE_RETURN_HOME)
        self.assertEqual(route.home_waypoint_name, "kitchen")
        self.assertTrue(route.loop)
        self.assertEqual([waypoint.name for waypoint in route.waypoints], ["kitchen", "table", "kitchen", "counter"])

    def test_load_service_points_file(self) -> None:
        path = (
            Path(__file__).resolve().parents[1]
            / "ros2_ws"
            / "src"
            / "sn15_patrol"
            / "patrol_points"
            / "service_points.txt"
        )
        route = load_patrol_route(path)

        self.assertEqual(route.frame_id, "map")
        self.assertEqual(route.mode, PATROL_MODE_TABLE_COUNTER)
        self.assertEqual(route.home_waypoint_name, "kitchen")
        self.assertEqual(route.counter_waypoint_name, "counter")
        self.assertEqual(
            [waypoint.name for waypoint in route.waypoints],
            ["t1", "t2", "t3", "t4", "t5", "t6", "counter", "kitchen"],
        )

    def test_table_counter_mode_uses_defined_table_prefix(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            table3 3.0 0.0 0.0
            table4 4.0 0.0 0.0
            table5 5.0 0.0 0.0
            counter 6.0 0.0 0.0
            """
        )

        self.assertEqual(route.mode, PATROL_MODE_TABLE_COUNTER)
        self.assertFalse(route.loop)
        self.assertEqual(route.home_waypoint_name, "kitchen")
        self.assertEqual(route.counter_waypoint_name, "counter")
        self.assertEqual(
            [waypoint.name for waypoint in route.waypoints],
            ["table1", "table2", "table3", "table4", "table5", "counter", "kitchen"],
        )

    def test_table_counter_mode_rejects_missing_table_gap(self) -> None:
        with self.assertRaisesRegex(ValueError, "missing: table2"):
            parse_patrol_text(
                """
                frame_id=map
                loop=false
                mode=table_counter
                home=kitchen

                kitchen 0.0 0.0 0.0
                table1 1.0 0.0 0.0
                table3 3.0 0.0 0.0
                counter 4.0 0.0 0.0
                """
            )

    def test_table_counter_trip_uses_selected_tables_only(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            table3 3.0 0.0 0.0
            counter 4.0 0.0 0.0
            """
        )

        trip = table_counter_trip_waypoints(route, "table1,table3")

        self.assertEqual([waypoint.name for waypoint in trip], ["table1", "table3", "counter", "kitchen"])

    def test_table_counter_trip_accepts_t_names(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            t1 1.0 0.0 0.0
            t2 2.0 0.0 0.0
            t3 3.0 0.0 0.0
            counter 4.0 0.0 0.0
            """
        )

        trip = table_counter_trip_waypoints(route, "mode2:t1,t3")

        self.assertEqual([waypoint.name for waypoint in trip], ["t1", "t3", "counter", "kitchen"])

    def test_table_counter_trip_accepts_with_between_tables(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            table3 3.0 0.0 0.0
            table4 4.0 0.0 0.0
            table5 5.0 0.0 0.0
            table6 6.0 0.0 0.0
            table7 7.0 0.0 0.0
            table8 8.0 0.0 0.0
            table9 9.0 0.0 0.0
            table10 10.0 0.0 0.0
            counter 11.0 0.0 0.0
            """
        )

        trip = table_counter_trip_waypoints(route, "table4 with table10")

        self.assertEqual([waypoint.name for waypoint in trip], ["table4", "table10", "counter", "kitchen"])

    def test_table_counter_trip_rejects_duplicate_selection(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            counter 3.0 0.0 0.0
            """
        )

        with self.assertRaisesRegex(ValueError, "duplicated"):
            table_counter_trip_waypoints(route, "table1 table1")

    def test_service_trip_modes_select_counter_or_home_flow(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            table3 3.0 0.0 0.0
            table4 4.0 0.0 0.0
            counter 5.0 0.0 0.0
            """
        )

        cases = {
            "mode1:table2": ["table2", "counter", "kitchen"],
            "mode2:table1,table3": ["table1", "table3", "counter", "kitchen"],
            "mode3:table2": ["table2", "kitchen"],
            "mode4:table1,table4": ["table1", "table4", "kitchen"],
        }

        for command, expected_names in cases.items():
            with self.subTest(command=command):
                trip = table_counter_trip_waypoints(route, command)
                self.assertEqual([waypoint.name for waypoint in trip], expected_names)

    def test_mode4_accepts_with_between_tables(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            table3 3.0 0.0 0.0
            table4 4.0 0.0 0.0
            table5 5.0 0.0 0.0
            table6 6.0 0.0 0.0
            counter 7.0 0.0 0.0
            """
        )

        trip = table_counter_trip_waypoints(route, "mode4:table2 with table6")

        self.assertEqual([waypoint.name for waypoint in trip], ["table2", "table6", "kitchen"])

    def test_mode1_rejects_multiple_tables(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            counter 3.0 0.0 0.0
            """
        )

        with self.assertRaisesRegex(ValueError, "mode1 requires exactly one table"):
            table_counter_trip_waypoints(route, "mode1:table1,table2")

    def test_single_table_modes_reject_all_tables(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            counter 3.0 0.0 0.0
            """
        )

        for command in ("mode1:all_tables", "mode3:all_tables"):
            with self.subTest(command=command):
                with self.assertRaisesRegex(ValueError, "requires exactly one table"):
                    table_counter_trip_waypoints(route, command)

    def test_mode4_all_tables_returns_all_tables_then_kitchen(self) -> None:
        route = parse_patrol_text(
            """
            frame_id=map
            loop=false
            mode=table_counter
            home=kitchen
            counter=counter

            kitchen 0.0 0.0 0.0
            table1 1.0 0.0 0.0
            table2 2.0 0.0 0.0
            table3 3.0 0.0 0.0
            counter 4.0 0.0 0.0
            """
        )

        trip = table_counter_trip_waypoints(route, "mode4:all_tables")

        self.assertEqual([waypoint.name for waypoint in trip], ["table1", "table2", "table3", "kitchen"])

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

    def test_config_defaults_retry_failed_nav2_goals(self) -> None:
        config = PatrolMissionConfig(points_path="points.json")

        self.assertTrue(config.retry_failed_goals)
        self.assertEqual(config.failed_goal_retry_delay_s, 2.0)

    def test_config_rejects_negative_failed_goal_retry_delay(self) -> None:
        with self.assertRaisesRegex(ValueError, "failed_goal_retry_delay_s"):
            PatrolMissionConfig(points_path="points.json", failed_goal_retry_delay_s=-0.1).validate()
