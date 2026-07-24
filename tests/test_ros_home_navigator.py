from pathlib import Path
from unittest import TestCase
import xml.etree.ElementTree as ET

from sn15_bringup.home_navigator import (
    local_pose_alignment_duration_budget_s,
    local_pose_alignment_command,
    normalize_angle,
    select_path_staging_waypoint,
    should_use_local_pose_alignment,
    should_use_local_yaw_alignment,
    yaw_alignment_command,
)


class HomeNavigatorCoreTests(TestCase):
    def test_near_home_pose_uses_local_pose_alignment_radius(self) -> None:
        self.assertTrue(
            should_use_local_pose_alignment(
                1.20,
                2.33,
                1.63,
                2.54,
                max_distance_m=0.85,
            )
        )
        self.assertFalse(
            should_use_local_pose_alignment(
                1.0,
                1.0,
                1.63,
                2.54,
                max_distance_m=0.85,
            )
        )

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
            0.15,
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
        self.assertAlmostEqual(final_yaw_error, -0.15)
        self.assertLessEqual(abs(phase_error), 0.35)

    def test_local_pose_alignment_rotates_until_bearing_is_inside_heading_gate(self) -> None:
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
        self.assertEqual(phase, "turn_to_home")
        self.assertEqual(linear, 0.0)
        self.assertGreater(distance, 0.08)
        self.assertGreater(phase_error, 0.35)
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

    def test_local_pose_alignment_duration_budget_covers_drive_and_yaw_time(self) -> None:
        budget_s = local_pose_alignment_duration_budget_s(
            2.38,
            2.57,
            2.58,
            1.663,
            2.723,
            -0.016,
            max_linear_mps=0.08,
            max_angular_radps=0.12,
            min_duration_s=25.0,
            max_duration_s=90.0,
            margin_s=8.0,
        )
        self.assertGreater(budget_s, 35.0)
        self.assertLessEqual(budget_s, 90.0)

    def test_path_staging_selects_short_waypoint_along_global_path(self) -> None:
        waypoint = select_path_staging_waypoint(
            [(5.8, 1.65), (5.0, 1.65), (4.0, 2.0), (1.63, 2.30)],
            target_distance_m=0.70,
            min_distance_m=0.35,
            max_distance_m=1.00,
            min_remaining_distance_m=0.60,
        )
        self.assertIsNotNone(waypoint)
        assert waypoint is not None
        x_m, y_m, yaw_rad, staged_distance_m = waypoint
        self.assertAlmostEqual(x_m, 5.10)
        self.assertAlmostEqual(y_m, 1.65)
        self.assertAlmostEqual(yaw_rad, 3.141592653589793)
        self.assertAlmostEqual(staged_distance_m, 0.70)

    def test_path_staging_skips_short_paths(self) -> None:
        waypoint = select_path_staging_waypoint(
            [(0.0, 0.0), (0.30, 0.0), (0.50, 0.0)],
            target_distance_m=0.70,
            min_distance_m=0.35,
            max_distance_m=1.00,
            min_remaining_distance_m=0.60,
        )
        self.assertIsNone(waypoint)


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

    def test_nav2_recovery_nodes_have_exactly_two_children(self) -> None:
        tree_path = self.repo_root / "ros2_ws/src/sn15_bringup/behavior_trees/sn15_replanning_with_backtrack.xml"
        root = ET.parse(tree_path).getroot()

        for node in root.iter("RecoveryNode"):
            children = [child for child in list(node) if isinstance(child.tag, str)]
            self.assertEqual(
                len(children),
                2,
                f"RecoveryNode {node.attrib.get('name', '<unnamed>')} must have exactly two children",
            )

    def test_follow_path_recovery_clears_local_costmap_without_reusing_backup_path(self) -> None:
        tree_path = self.repo_root / "ros2_ws/src/sn15_bringup/behavior_trees/sn15_replanning_with_backtrack.xml"
        root = ET.parse(tree_path).getroot()
        follow_recovery = next(node for node in root.iter("RecoveryNode") if node.attrib.get("name") == "FollowPath")
        children = [child for child in list(follow_recovery) if isinstance(child.tag, str)]

        self.assertEqual(children[0].tag, "Sequence")
        self.assertEqual(children[0].attrib.get("name"), "SelectGoalCheckerAndFollowPath")
        self.assertEqual([child.tag for child in children[0]], ["GoalCheckerSelector", "FollowPath"])
        self.assertEqual(children[1].tag, "Sequence")
        self.assertEqual([child.tag for child in children[1]], ["WouldAControllerRecoveryHelp", "ClearEntireCostmap", "BackUp"])
        backup = next(child for child in children[1] if child.tag == "BackUp")
        self.assertEqual(backup.attrib.get("backup_dist"), "0.25")
        self.assertEqual(backup.attrib.get("backup_speed"), "0.035")

    def test_planner_recovery_clears_costmaps_and_backs_up_before_navigation_recovery(self) -> None:
        tree_path = self.repo_root / "ros2_ws/src/sn15_bringup/behavior_trees/sn15_replanning_with_backtrack.xml"
        root = ET.parse(tree_path).getroot()
        planner_recovery = next(node for node in root.iter("RecoveryNode") if node.attrib.get("name") == "ComputePathToPose")
        children = [child for child in list(planner_recovery) if isinstance(child.tag, str)]

        self.assertEqual(children[1].tag, "Sequence")
        self.assertEqual(
            [child.tag for child in children[1]],
            ["WouldAPlannerRecoveryHelp", "ClearEntireCostmap", "ClearEntireCostmap", "BackUp"],
        )
        clear_services = [child.attrib.get("service_name") for child in children[1] if child.tag == "ClearEntireCostmap"]
        self.assertEqual(
            clear_services,
            ["global_costmap/clear_entirely_global_costmap", "local_costmap/clear_entirely_local_costmap"],
        )
        backup = next(child for child in children[1] if child.tag == "BackUp")
        self.assertEqual(backup.attrib.get("backup_dist"), "0.25")
        self.assertEqual(backup.attrib.get("backup_speed"), "0.035")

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

    def test_go_home_waits_for_cancel_all_before_dispatching_replacement_goal(self) -> None:
        source = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/sn15_bringup/home_navigator.py"
        ).read_text(encoding="utf-8")
        self.assertIn("cancel_all_before_navigation", source)
        self.assertIn("cancel_all_timeout_s", source)
        self.assertIn("_pending_cancel_future", source)
        self.assertIn("_begin_cancel_active_nav2_goals", source)
        self.assertIn("_begin_pre_navigation_preflight", source)
        self.assertIn("_pre_navigation_preflight_done", source)
        self.assertIn("Nav2 cancel-all completed return_code=", source)
        self.assertLess(
            source.index("if self._pending_cancel_future is not None:"),
            source.index("if self._pending_preflight_futures:"),
        )

    def test_go_home_preflight_waits_for_drive_reset_and_costmap_clear(self) -> None:
        source = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/sn15_bringup/home_navigator.py"
        ).read_text(encoding="utf-8")
        launch = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/launch/sn15_vision_nav.launch.py"
        ).read_text(encoding="utf-8")

        self.assertIn("from nav2_msgs.srv import ClearEntireCostmap", source)
        self.assertIn("pre_navigation_service_timeout_s", source)
        self.assertIn("pre_navigation_clear_costmap_services", source)
        self.assertIn("_clear_costmaps_for_navigation", source)
        self.assertIn('"/sn15_drive_bridge/lock_wheels"', launch)
        self.assertIn('"/sn15_safety_gate/reset"', launch)
        self.assertIn('"/local_costmap/clear_entirely_local_costmap"', launch)
        self.assertIn('"/global_costmap/clear_entirely_global_costmap"', launch)

    def test_go_home_reports_nav2_result_error_code_and_failure_state(self) -> None:
        source = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/sn15_bringup/home_navigator.py"
        ).read_text(encoding="utf-8")
        self.assertIn("GoalStatus.STATUS_SUCCEEDED", source)
        self.assertIn("error_code", source)
        self.assertIn("error_msg", source)
        self.assertIn('state = "finished" if', source)
        self.assertIn('else "failed"', source)

    def test_go_home_uses_bounded_local_pose_controller_for_near_home(self) -> None:
        source = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/sn15_bringup/home_navigator.py"
        ).read_text(encoding="utf-8")
        launch = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/launch/sn15_vision_nav.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn("local_pose_align_enabled", source)
        self.assertIn("local_pose_align_max_distance_m", source)
        self.assertIn("local_pose_alignment_duration_budget_s", source)
        self.assertIn("local_pose_align_max_pose_jump_m", source)
        self.assertIn("_local_align_last_progress_phase", source)
        self.assertIn("self._local_align_last_progress_phase != phase", source)
        self.assertIn("_start_local_pose_alignment", source)
        self.assertIn('"local_pose_align_enabled": True', launch)
        self.assertIn('"local_pose_align_max_distance_m": 0.85', launch)
        self.assertIn('"local_pose_align_rotate_only_heading_rad": 0.70', launch)
        self.assertIn('"local_pose_align_max_duration_s": 90.0', launch)
        self.assertIn("nav2_home_progress_watchdog_enabled", source)
        self.assertIn("_tick_nav2_home_progress_watchdog", source)
        self.assertIn("_cancel_active_nav2_home", source)
        self.assertIn('"nav2_home_progress_watchdog_enabled": True', launch)
        self.assertIn("nav2_home_distance_growth_watchdog_enabled", source)
        self.assertIn("_nav2_home_distance_growth_is_sustained", source)
        self.assertIn('"nav2_home_distance_growth_watchdog_enabled": False', launch)
        self.assertIn('"nav2_home_max_distance_growth_m": 1.25', launch)
        self.assertIn('"nav2_home_distance_growth_timeout_s": 10.0', launch)
        self.assertIn('"nav2_home_no_progress_timeout_s": 18.0', launch)
        self.assertIn('"nav2_home_rotate_only_timeout_s": 24.0', launch)
        self.assertIn("_nav2_home_command_is_rotate_only", source)
        self.assertIn("_active_nav2_home_last_yaw_progress_s", source)
        self.assertIn("rotate-only without yaw progress", source)
        self.assertIn("_nav2_home_command_is_blocked", source)
        self.assertIn("from nav2_msgs.action import ComputePathToPose, NavigateToPose", source)
        self.assertIn("path_staging_enabled", source)
        self.assertIn("select_path_staging_waypoint", source)
        self.assertIn("_begin_path_staging", source)
        self.assertIn("_on_path_stage_result", source)
        self.assertIn("_dispatch_nav2_goal(stage_goal, phase=\"stage\", followup_goal=final_goal)", source)
        self.assertIn('"path_staging_enabled": True', launch)
        self.assertIn('"path_staging_target_distance_m": 0.70', launch)
        self.assertIn('"path_staging_min_goal_distance_m": 1.20', launch)

    def test_save_home_is_a_safe_orchestrated_operation_from_rviz(self) -> None:
        source = (
            self.repo_root
            / "ros2_ws/src/sn15_bringup/sn15_bringup/home_navigator.py"
        ).read_text(encoding="utf-8")
        panel = (
            self.repo_root
            / "ros2_ws/src/sn15_rviz_plugins/src/safety_panel.cpp"
        ).read_text(encoding="utf-8")

        self.assertIn('self.create_service(Trigger, "~/save_current_pose_as_home"', source)
        self.assertIn('self.create_client(Trigger, "/sn15_map_odom_anchor/save_current_pose_as_home")', source)
        self.assertIn("_stop_all_motion_for_pose_reset", source)
        self.assertIn("CancelGoal.Request()", source)
        self.assertIn("_publish_zero_cmd()", source)
        self.assertIn("/sn15_home_navigator/save_current_pose_as_home", panel)
        self.assertIn("/sn15_map_odom_anchor/reset_to_saved_home", panel)
        self.assertIn("Unlock Wheels requested: resetting pose to saved home first", panel)
        self.assertIn("sendDriveService(unlock_wheels_client_", panel)
        self.assertNotIn(
            'save_home_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_map_odom_anchor/save_current_pose_as_home")',
            panel,
        )
