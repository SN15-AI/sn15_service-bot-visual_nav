from pathlib import Path
import sys
from unittest import TestCase
import xml.etree.ElementTree as ET

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.safety_gate_core import (
    DirectionalDepthSafetyConfig,
    DirectionalDepthSafetyLatchConfig,
    DirectionalDepthSafetyLatchState,
    UltrasonicReading,
    UltrasonicSafetyConfig,
    UltrasonicSafetyLatchState,
    apply_motion_deadband,
    apply_directional_depth_safety,
    apply_ultrasonic_safety,
    clamp_linear_velocity,
    clamp_velocity,
    scan_directional_depth_safety_state,
    SafetyGateConfig,
    ultrasonic_stop_distance_for_sensor,
    ultrasonic_safety_state,
    update_directional_depth_safety_latch,
    update_ultrasonic_safety_latch,
)


class SafetyGateCoreTests(TestCase):
    def test_rejects_invalid_watchdog_timeout(self) -> None:
        with self.assertRaisesRegex(ValueError, "watchdog_timeout_s"):
            SafetyGateConfig(watchdog_timeout_s=0.0).validate()

    def test_rejects_invalid_zero_publish_period(self) -> None:
        with self.assertRaisesRegex(ValueError, "zero_publish_period_s"):
            SafetyGateConfig(zero_publish_period_s=-0.1).validate()

    def test_rejects_invalid_state_publish_period(self) -> None:
        with self.assertRaisesRegex(ValueError, "state_publish_period_s"):
            SafetyGateConfig(state_publish_period_s=0.0).validate()

    def test_accepts_positive_periods(self) -> None:
        SafetyGateConfig(watchdog_timeout_s=0.35, zero_publish_period_s=0.05, state_publish_period_s=1.0).validate()

    def test_rejects_invalid_velocity_limits(self) -> None:
        with self.assertRaisesRegex(ValueError, "max_linear_mps"):
            SafetyGateConfig(max_linear_mps=0.0).validate()
        with self.assertRaisesRegex(ValueError, "max_reverse_linear_mps"):
            SafetyGateConfig(max_linear_mps=0.2, max_reverse_linear_mps=-0.1).validate()
        with self.assertRaisesRegex(ValueError, "max_reverse_linear_mps"):
            SafetyGateConfig(max_linear_mps=0.2, max_reverse_linear_mps=0.3).validate()
        with self.assertRaisesRegex(ValueError, "max_angular_radps"):
            SafetyGateConfig(max_angular_radps=0.0).validate()
        with self.assertRaisesRegex(ValueError, "linear_deadband_mps"):
            SafetyGateConfig(linear_deadband_mps=-0.01).validate()
        with self.assertRaisesRegex(ValueError, "angular_deadband_radps"):
            SafetyGateConfig(angular_deadband_radps=-0.01).validate()

    def test_clamps_velocity_symmetrically(self) -> None:
        self.assertEqual(clamp_velocity(1.0, 0.25), 0.25)
        self.assertEqual(clamp_velocity(-1.0, 0.25), -0.25)
        self.assertEqual(clamp_velocity(0.1, 0.25), 0.1)

    def test_clamps_reverse_linear_velocity_independently(self) -> None:
        self.assertEqual(clamp_linear_velocity(1.0, 0.25, 0.0), 0.25)
        self.assertEqual(clamp_linear_velocity(-1.0, 0.25, 0.0), -0.0)
        self.assertEqual(clamp_linear_velocity(-1.0, 0.25, 0.05), -0.05)

    def test_motion_deadband_removes_sub_threshold_chatter(self) -> None:
        config = SafetyGateConfig(linear_deadband_mps=0.015, angular_deadband_radps=0.06)

        self.assertEqual(apply_motion_deadband(0.014, -0.059, config=config), (0.0, 0.0))
        self.assertEqual(apply_motion_deadband(0.02, -0.08, config=config), (0.02, -0.08))
        self.assertEqual(apply_motion_deadband(0.02, -0.04, config=config), (0.02, -0.04))

    def test_directional_depth_safety_blocks_forward_but_allows_reverse_escape(self) -> None:
        config = DirectionalDepthSafetyConfig(
            forward_stop_distance_m=0.46,
            forward_half_angle_rad=0.2,
            rotation_swept_radius_m=0.45,
            min_blocked_points=2,
        )
        state = scan_directional_depth_safety_state(
            [1.0, 0.42, 0.40, 1.0],
            angle_min=-0.15,
            angle_increment=0.10,
            range_min=0.12,
            range_max=2.5,
            config=config,
        )

        self.assertTrue(state.front_blocked)

        self.assertEqual(apply_directional_depth_safety(0.10, 0.0, depth_state=state, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_directional_depth_safety(0.0, 0.15, depth_state=state, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_directional_depth_safety(-0.04, 0.0, depth_state=state, config=config), (-0.04, 0.0, False))

    def test_directional_depth_safety_requires_multiple_front_points(self) -> None:
        config = DirectionalDepthSafetyConfig(
            forward_stop_distance_m=0.46,
            forward_half_angle_rad=0.2,
            min_blocked_points=2,
            forward_corridor_half_width_m=0.2,
        )
        state = scan_directional_depth_safety_state(
            [1.0, 0.42, 1.0, 1.0],
            angle_min=-0.15,
            angle_increment=0.10,
            range_min=0.12,
            range_max=2.5,
            config=config,
        )

        self.assertFalse(state.front_blocked)

    def test_directional_depth_safety_blocks_forward_corner_swept_path(self) -> None:
        config = DirectionalDepthSafetyConfig(
            forward_stop_distance_m=0.46,
            forward_half_angle_rad=0.2,
            forward_corridor_start_m=-0.05,
            forward_corridor_stop_m=0.85,
            forward_corridor_half_width_m=0.48,
            min_blocked_points=2,
        )
        state = scan_directional_depth_safety_state(
            [0.70, 0.62, 2.0],
            angle_min=0.70,
            angle_increment=0.08,
            range_min=0.12,
            range_max=2.5,
            config=config,
        )

        self.assertEqual(state.blocked_points, 0)
        self.assertEqual(state.corridor_blocked_points, 2)
        self.assertTrue(state.front_blocked)
        self.assertEqual(apply_directional_depth_safety(0.08, 0.20, depth_state=state, config=config), (0.0, 0.0, True))
        self.assertEqual(state.rotation_blocked_points, 0)
        self.assertEqual(apply_directional_depth_safety(0.0, 0.20, depth_state=state, config=config), (0.0, 0.20, False))
        self.assertEqual(apply_directional_depth_safety(-0.04, 0.0, depth_state=state, config=config), (-0.04, 0.0, False))

    def test_directional_depth_safety_blocks_rotation_inside_swept_radius(self) -> None:
        config = DirectionalDepthSafetyConfig(
            forward_stop_distance_m=0.46,
            forward_half_angle_rad=0.2,
            rotation_swept_radius_m=0.40,
            min_blocked_points=2,
        )
        state = scan_directional_depth_safety_state(
            [0.34, 0.36, 1.0],
            angle_min=-0.05,
            angle_increment=0.05,
            range_min=0.12,
            range_max=2.5,
            config=config,
        )

        self.assertTrue(state.front_blocked)
        self.assertEqual(state.rotation_blocked_points, 2)
        self.assertEqual(apply_directional_depth_safety(0.0, 0.20, depth_state=state, config=config), (0.0, 0.0, True))

    def test_directional_depth_latch_requires_consecutive_blocked_and_clear_scans(self) -> None:
        config = DirectionalDepthSafetyLatchConfig(trigger_consecutive_scans=3, release_consecutive_scans=2)
        state = DirectionalDepthSafetyLatchState()

        state = update_directional_depth_safety_latch(state, raw_blocked=True, config=config)
        self.assertFalse(state.blocked)
        state = update_directional_depth_safety_latch(state, raw_blocked=False, config=config)
        self.assertFalse(state.blocked)

        for _ in range(3):
            state = update_directional_depth_safety_latch(state, raw_blocked=True, config=config)
        self.assertTrue(state.blocked)

        state = update_directional_depth_safety_latch(state, raw_blocked=False, config=config)
        self.assertTrue(state.blocked)
        state = update_directional_depth_safety_latch(state, raw_blocked=False, config=config)
        self.assertFalse(state.blocked)

    def test_directional_depth_safety_can_use_latched_front_blocked_state(self) -> None:
        config = DirectionalDepthSafetyConfig(
            forward_stop_distance_m=0.46,
            forward_half_angle_rad=0.2,
            min_blocked_points=2,
        )
        raw_blocked = scan_directional_depth_safety_state(
            [0.42, 0.40, 1.0],
            angle_min=-0.05,
            angle_increment=0.05,
            range_min=0.12,
            range_max=2.5,
            config=config,
        )

        self.assertTrue(raw_blocked.front_blocked)
        self.assertEqual(
            apply_directional_depth_safety(
                0.08,
                0.0,
                depth_state=raw_blocked,
                config=config,
                front_blocked_override=False,
            ),
            (0.08, 0.0, False),
        )

    def test_ultrasonic_safety_blocks_forward_but_allows_reverse_escape(self) -> None:
        config = UltrasonicSafetyConfig(stop_distance_m=0.45)
        state = ultrasonic_safety_state(
            (
                UltrasonicReading("front_left", 1.0, 0.03, 4.0, 0.01),
                UltrasonicReading("front_center", 0.31, 0.03, 4.0, 0.01),
                UltrasonicReading("front_right", 0.9, 0.03, 4.0, 0.01),
            ),
            expected_sensor_names=("front_left", "front_center", "front_right"),
            config=config,
        )

        self.assertTrue(state.blocked)
        self.assertEqual(state.blocked_sensors, ("front_center",))
        self.assertEqual(apply_ultrasonic_safety(0.08, 0.0, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_ultrasonic_safety(-0.04, 0.0, ultrasonic_state=state, latched_blocked=True, config=config), (-0.04, 0.0, False))

    def test_ultrasonic_safety_allows_forward_with_side_or_rear_obstacle(self) -> None:
        config = UltrasonicSafetyConfig(stop_distance_m=0.25)
        state = ultrasonic_safety_state(
            (
                UltrasonicReading("right", 0.17, 0.03, 4.0, 0.01),
                UltrasonicReading("middle_back", 0.18, 0.03, 4.0, 0.01),
                UltrasonicReading("front_center", 0.80, 0.03, 4.0, 0.01),
            ),
            expected_sensor_names=("right", "middle_back", "front_center"),
            config=config,
        )

        self.assertTrue(state.blocked)
        self.assertEqual(state.blocked_sensors, ("middle_back", "right"))
        self.assertEqual(apply_ultrasonic_safety(0.08, 0.0, ultrasonic_state=state, latched_blocked=True, config=config), (0.08, 0.0, False))
        self.assertEqual(apply_ultrasonic_safety(-0.04, 0.0, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_ultrasonic_safety(0.0, -0.12, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_ultrasonic_safety(0.0, 0.12, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))

    def test_ultrasonic_rear_corners_block_matching_rotation_direction(self) -> None:
        config = UltrasonicSafetyConfig(stop_distance_m=0.25)
        state = ultrasonic_safety_state(
            (
                UltrasonicReading("back_left", 0.17, 0.03, 4.0, 0.01),
                UltrasonicReading("back_right", 0.17, 0.03, 4.0, 0.01),
            ),
            expected_sensor_names=("back_left", "back_right"),
            config=config,
        )

        self.assertEqual(state.blocked_sensors, ("back_left", "back_right"))
        self.assertEqual(apply_ultrasonic_safety(0.0, 0.12, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_ultrasonic_safety(0.0, -0.12, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))

    def test_ultrasonic_middle_back_blocks_either_rotation_direction(self) -> None:
        config = UltrasonicSafetyConfig(stop_distance_m=0.25)
        state = ultrasonic_safety_state(
            (UltrasonicReading("middle_back", 0.18, 0.03, 4.0, 0.01),),
            expected_sensor_names=("middle_back",),
            config=config,
        )

        self.assertEqual(state.blocked_sensors, ("middle_back",))
        self.assertEqual(apply_ultrasonic_safety(0.0, 0.12, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_ultrasonic_safety(0.0, -0.12, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))

    def test_ultrasonic_safety_treats_clear_saturated_readings_as_traversable(self) -> None:
        config = UltrasonicSafetyConfig(stop_distance_m=0.45)
        state = ultrasonic_safety_state(
            (
                UltrasonicReading("front_left", 0.50, 0.03, 4.0, 0.01),
                UltrasonicReading("front_center", 0.50, 0.03, 4.0, 0.01),
                UltrasonicReading("front_right", 0.50, 0.03, 4.0, 0.01),
            ),
            expected_sensor_names=("front_left", "front_center", "front_right"),
            config=config,
        )

        self.assertFalse(state.blocked)
        self.assertEqual(state.fresh_sensor_count, 3)
        self.assertEqual(state.min_range_m, 0.50)

    def test_ultrasonic_safety_uses_front_and_rear_stop_distances(self) -> None:
        config = UltrasonicSafetyConfig(
            stop_distance_m=0.25,
            front_stop_distance_m=0.50,
            rear_stop_distance_m=0.20,
        )
        state = ultrasonic_safety_state(
            (
                UltrasonicReading("front_center", 0.49, 0.03, 4.0, 0.01),
                UltrasonicReading("back_left", 0.21, 0.03, 4.0, 0.01),
                UltrasonicReading("middle_back", 0.20, 0.03, 4.0, 0.01),
            ),
            expected_sensor_names=("front_center", "back_left", "middle_back"),
            config=config,
        )

        self.assertEqual(ultrasonic_stop_distance_for_sensor("front_center", config=config), 0.50)
        self.assertEqual(ultrasonic_stop_distance_for_sensor("back_left", config=config), 0.20)
        self.assertEqual(ultrasonic_stop_distance_for_sensor("left", config=config), 0.20)
        self.assertEqual(state.blocked_sensors, ("front_center", "middle_back"))
        self.assertEqual(apply_ultrasonic_safety(0.08, 0.0, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))
        self.assertEqual(apply_ultrasonic_safety(-0.04, 0.0, ultrasonic_state=state, latched_blocked=True, config=config), (0.0, 0.0, True))

    def test_ultrasonic_safety_ignores_invalid_and_reports_stale_sensors(self) -> None:
        config = UltrasonicSafetyConfig(stop_distance_m=0.45, stale_timeout_s=0.45)
        state = ultrasonic_safety_state(
            (
                UltrasonicReading("front_left", 0.02, 0.03, 4.0, 0.01),
                UltrasonicReading("front_center", 0.40, 0.03, 4.0, 0.80),
            ),
            expected_sensor_names=("front_left", "front_center", "front_right"),
            config=config,
        )

        self.assertFalse(state.blocked)
        self.assertEqual(state.fresh_sensor_count, 0)
        self.assertEqual(state.stale_sensors, ("front_center", "front_right"))

    def test_ultrasonic_stale_can_be_configured_fail_closed(self) -> None:
        config = UltrasonicSafetyConfig(stale_blocks_forward=True)
        state = ultrasonic_safety_state(
            (),
            expected_sensor_names=("front_left", "front_center", "front_right"),
            config=config,
        )

        self.assertTrue(state.blocked)
        self.assertEqual(state.stale_sensor_count, 3)

    def test_ultrasonic_latch_requires_consecutive_blocked_and_clear_readings(self) -> None:
        config = UltrasonicSafetyConfig(trigger_consecutive_readings=2, release_consecutive_readings=2)
        state = UltrasonicSafetyLatchState()

        state = update_ultrasonic_safety_latch(state, raw_blocked=True, config=config)
        self.assertFalse(state.blocked)
        state = update_ultrasonic_safety_latch(state, raw_blocked=True, config=config)
        self.assertTrue(state.blocked)
        state = update_ultrasonic_safety_latch(state, raw_blocked=False, config=config)
        self.assertTrue(state.blocked)
        state = update_ultrasonic_safety_latch(state, raw_blocked=False, config=config)
        self.assertFalse(state.blocked)

    def test_navigation_behavior_trees_do_not_spin_in_place_for_recovery(self) -> None:
        tree_dir = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "behavior_trees"
        for tree_name in (
            "sn15_abort_on_stuck.xml",
            "sn15_through_poses_abort_on_stuck.xml",
            "sn15_replanning_with_backtrack.xml",
            "sn15_through_poses_replanning_with_backtrack.xml",
        ):
            root = ET.parse(tree_dir / tree_name).getroot()
            tags = {element.tag for element in root.iter()}

            self.assertNotIn("Spin", tags)

    def test_patrol_behavior_tree_matches_bounded_motion_recovery_config(self) -> None:
        tree_path = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_patrol" / "behavior_trees" / "sn15_patrol_replanning.xml"
        root = ET.parse(tree_path).getroot()
        tags = {element.tag for element in root.iter()}
        backups = list(root.iter("BackUp"))

        self.assertIn("Wait", tags)
        self.assertIn("ClearEntireCostmap", tags)
        self.assertIn("PathExpiringTimer", tags)
        self.assertEqual(len(backups), 3)
        self.assertTrue(all(backup.attrib.get("backup_dist") == "0.05" for backup in backups))
        self.assertTrue(all(backup.attrib.get("backup_speed") == "0.055" for backup in backups))
        self.assertTrue(all(timer.attrib.get("seconds") == "10" for timer in root.iter("PathExpiringTimer")))
        self.assertIn("RoundRobin", tags)
        self.assertNotIn("Spin", tags)

    def test_validation_behavior_trees_select_goal_checker_before_follow_path(self) -> None:
        tree_dir = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "behavior_trees"
        for tree_name in ("sn15_abort_on_stuck.xml", "sn15_through_poses_abort_on_stuck.xml"):
            root = ET.parse(tree_dir / tree_name).getroot()
            tags = {element.tag for element in root.iter()}
            follow_path_nodes = list(root.iter("FollowPath"))

            self.assertIn("GoalCheckerSelector", tags)
            self.assertTrue(follow_path_nodes)
            for node in follow_path_nodes:
                self.assertEqual(node.attrib.get("goal_checker_id"), "{selected_goal_checker}")

    def test_nav2_params_load_bounded_backup_recovery_without_spin(self) -> None:
        params_path = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "config" / "nav2_params.yaml"
        params = yaml.safe_load(params_path.read_text())
        bt_nav_params = params["bt_navigator"]["ros__parameters"]
        behavior_params = params["behavior_server"]["ros__parameters"]
        behavior_plugins = behavior_params["behavior_plugins"]

        self.assertNotIn("plugin_lib_names", bt_nav_params)
        self.assertNotIn("spin", behavior_plugins)
        self.assertEqual(behavior_plugins, ["backup", "wait"])
        self.assertEqual(behavior_params["backup"]["plugin"], "nav2_behaviors::BackUp")
        local_obstacle = params["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]
        global_obstacle = params["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]
        self.assertIn("rplidar_scan", local_obstacle["observation_sources"])
        self.assertIn("rplidar_scan", global_obstacle["observation_sources"])
        self.assertIn("ultrasonic_obstacle_scan", local_obstacle["observation_sources"])
        self.assertIn("ultrasonic_obstacle_scan", global_obstacle["observation_sources"])
        self.assertIn("oak_depth_scan", local_obstacle["observation_sources"])
        self.assertIn("oak_depth_scan", global_obstacle["observation_sources"])
        self.assertEqual(local_obstacle["rplidar_scan"]["topic"], "/sn15/rplidar/filtered_scan")
        self.assertEqual(global_obstacle["rplidar_scan"]["topic"], "/sn15/rplidar/filtered_scan")
        self.assertEqual(local_obstacle["ultrasonic_obstacle_scan"]["topic"], "/sn15/ultrasonic_obstacle_scan")
        self.assertEqual(global_obstacle["ultrasonic_obstacle_scan"]["topic"], "/sn15/ultrasonic_obstacle_scan")
        self.assertEqual(global_obstacle["oak_depth_scan"]["topic"], "/oak/rgbd/scan")
        self.assertTrue(local_obstacle["rplidar_scan"]["marking"])
        self.assertTrue(global_obstacle["rplidar_scan"]["marking"])
        self.assertTrue(local_obstacle["rplidar_scan"]["clearing"])
        self.assertTrue(global_obstacle["rplidar_scan"]["clearing"])
        self.assertTrue(local_obstacle["rplidar_scan"]["inf_is_valid"])
        self.assertTrue(global_obstacle["rplidar_scan"]["inf_is_valid"])
        self.assertTrue(local_obstacle["ultrasonic_obstacle_scan"]["marking"])
        self.assertTrue(local_obstacle["ultrasonic_obstacle_scan"]["clearing"])
        self.assertTrue(global_obstacle["ultrasonic_obstacle_scan"]["marking"])
        self.assertTrue(global_obstacle["ultrasonic_obstacle_scan"]["clearing"])

    def test_fastdds_profile_disables_builtin_shm_transport(self) -> None:
        profile_path = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "config" / "fastdds_no_shm.xml"
        root = ET.parse(profile_path).getroot()
        text_by_tag = {element.tag.split("}")[-1]: (element.text or "").strip() for element in root.iter()}

        self.assertEqual(text_by_tag["type"], "UDPv4")
        self.assertEqual(text_by_tag["useBuiltinTransports"], "false")
