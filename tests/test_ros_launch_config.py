from pathlib import Path
from unittest import TestCase


REPO_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "launch" / "sn15_vision_nav.launch.py"
OAKD_CONFIG = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "config" / "oakd_pro.yaml"
VSLAM_CONFIG = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "config" / "isaac_vslam.yaml"
NAV2_CONFIG = REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "config" / "nav2_params.yaml"


class RosLaunchConfigTests(TestCase):
    def test_launch_stages_oak_vslam_and_nav2_startup(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('DeclareLaunchArgument("oak_startup_delay_s"', launch_text)
        self.assertIn('DeclareLaunchArgument("vslam_startup_delay_s"', launch_text)
        self.assertIn('DeclareLaunchArgument("require_cuda"', launch_text)
        self.assertIn("OpaqueFunction(function=_cuda_preflight)", launch_text)
        self.assertLess(launch_text.index("safety_gate,"), launch_text.index("drive_bridge,"))
        self.assertIn("starting OAK-D driver", launch_text)
        self.assertIn("starting Isaac ROS VSLAM and VSLAM gate", launch_text)
        self.assertIn("starting OAK hardware depth, optional GPU stereo diagnostics", launch_text)
        self.assertIn("sn15_navigation_supervisor", launch_text)
        self.assertIn('DeclareLaunchArgument("enable_navigation_supervisor", default_value="True")', launch_text)
        self.assertIn("enable_navigation_supervisor", launch_text)
        self.assertIn('"estop_on_unready_after_ready": True', launch_text)
        self.assertIn("ess_depth,\n                                    disparity_baseline_patch,\n                                    depth_scan_projector,", launch_text)
        self.assertIn(
            "coverage_velocity_smoother,\n                                    coverage_velocity_smoother_lifecycle,\n                                    static_map_server,",
            launch_text,
        )
        self.assertIn(
            "static_map_lifecycle,\n                                    static_map_active_guard,\n                                    map_odom_anchor,",
            launch_text,
        )
        self.assertIn("starting nvblox perception before Nav2", launch_text)
        self.assertIn("nvblox_perception,\n                                            TimerAction(", launch_text)
        self.assertIn("starting Nav2 lifecycle stack", launch_text)
        self.assertIn("nav2,\n                                                    manual_teleop_relay,", launch_text)
        self.assertNotIn("lifecycle_manager_collision_monitor", launch_text)

    def test_visual_slam_container_exit_shuts_down_launch(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn("target_action=visual_slam", launch_text)
        self.assertIn("visual_slam_launch_container exited", launch_text)
        self.assertIn("shutdown_once = _shutdown_once_factory()", launch_text)
        self.assertIn("OpaqueFunction(function=shutdown_once", launch_text)
        self.assertIn("EmitEvent(event=Shutdown(reason=reason))", launch_text)

    def test_oak_navigation_profile_uses_stable_usb_and_direct_stereo_timing(self) -> None:
        config_text = OAKD_CONFIG.read_text()

        self.assertIn("driver:", config_text)
        self.assertNotIn("camera:", config_text)
        self.assertIn("i_usb_speed: SUPER", config_text)
        self.assertNotIn("i_usb_speed: HIGH", config_text)
        self.assertNotIn("i_usb_speed: SUPER_PLUS", config_text)
        self.assertIn("i_enable_sync: false", config_text)
        self.assertIn("i_enable_diagnostics: false", config_text)
        self.assertIn("i_fps: 15.0", config_text)
        self.assertIn("i_sync_threshold: 60", config_text)
        self.assertIn("i_sync_attempts: 20", config_text)
        self.assertIn("i_acc_freq: 250", config_text)
        self.assertIn("i_gyro_freq: 250", config_text)

    def test_oak_usb_monitor_is_enabled_for_runtime_superspeed_guard(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        setup_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "setup.py").read_text()

        self.assertIn('DeclareLaunchArgument("enable_oak_usb_monitor", default_value="True")', launch_text)
        self.assertIn('executable="sn15_oak_usb_monitor"', launch_text)
        self.assertIn('"minimum_runtime_speed_mbps": 5000.0', launch_text)
        self.assertIn('"enforce_estop": real_drive', launch_text)
        self.assertIn("sn15_oak_usb_monitor = sn15_bringup.oak_usb_monitor:main", setup_text)

    def test_oakd_pro_active_stereo_ir_is_enabled(self) -> None:
        config_text = OAKD_CONFIG.read_text()

        self.assertIn("i_enable_ir: true", config_text)
        self.assertIn("r_laser_dot_intensity: 0.4", config_text)
        self.assertIn("r_floodlight_intensity: 0.0", config_text)

    def test_navigation_launch_reduces_optional_rgb_bandwidth_by_default(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('DeclareLaunchArgument("oak_enable_color", default_value="False")', launch_text)
        self.assertIn('"enable_color": oak_enable_color', launch_text)
        self.assertIn("i_publish_topic: false", OAKD_CONFIG.read_text())
        self.assertIn('DeclareLaunchArgument("oak_enable_pointcloud", default_value="False")', launch_text)
        self.assertIn('"pointcloud.enable": oak_enable_pointcloud', launch_text)
        self.assertIn('"rgb_camera.color_profile": "320,200,5"', launch_text)
        self.assertIn('DeclareLaunchArgument("recorder_record_images", default_value="False")', launch_text)

    def test_navigation_uses_depth_image_scan_projection(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('package="sn15_bringup"', launch_text)
        self.assertIn('executable="sn15_depth_obstacle_scan"', launch_text)
        self.assertIn('("depth", depth_obstacle_depth_topic)', launch_text)
        self.assertIn('("depth_camera_info", depth_obstacle_camera_info_topic)', launch_text)
        self.assertIn('DeclareLaunchArgument("depth_obstacle_depth_topic", default_value="/oak/stereo/image_raw")', launch_text)
        self.assertIn(
            'DeclareLaunchArgument("depth_obstacle_camera_info_topic", default_value="/oak/stereo/camera_info")',
            launch_text,
        )
        self.assertIn('"output_frame": "base_link"', launch_text)
        self.assertIn('"min_obstacle_height_m": 0.08', launch_text)
        self.assertIn('"self_mask_front_m": 0.70', launch_text)
        self.assertIn('"self_mask_half_width_m": 0.34', launch_text)
        self.assertIn('"stamp_scans_with_current_time": True', launch_text)
        self.assertIn('"stale_depth_stop_timeout_s": 0.75', launch_text)
        self.assertIn('"watchdog_publish_period_s": 0.10', launch_text)
        self.assertIn('"state_publish_period_s": 0.25', launch_text)
        self.assertIn('"min_valid_depth_points": 512', launch_text)
        self.assertIn("'.lower() in ['true', '1', 'yes']) or ('", launch_text)
        self.assertIn('"perception_timeout_s": 1.5', launch_text)
        self.assertIn('"/sn15_vslam_gate/odometry"', launch_text)
        self.assertIn('"/sn15_depth_scan_projector/state"', launch_text)
        self.assertIn('"shutdown_on_terminal_state": True', launch_text)
        self.assertIn('target_action=coverage_sweep', launch_text)
        self.assertIn('"health_period_s": 0.1', launch_text)

    def test_collision_monitor_is_between_velocity_smoother_and_safety_gate(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        nav2_text = NAV2_CONFIG.read_text()
        controller_section = nav2_text.split("controller_server:", 1)[1].split("planner_server:", 1)[0]

        self.assertIn('FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"', launch_text)
        self.assertIn("collision_monitor:", nav2_text)
        self.assertNotIn('name="lifecycle_manager_collision_monitor"', launch_text)
        self.assertNotIn('DeclareLaunchArgument("enable_collision_monitor"', launch_text)
        self.assertIn('DeclareLaunchArgument("safety_gate_cmd_vel_in_topic", default_value="/sn15/collision_cmd_vel")', launch_text)
        self.assertIn('("cmd_vel_in", safety_gate_cmd_vel_in_topic)', launch_text)
        self.assertIn('DeclareLaunchArgument("safety_enforce_vslam_health", default_value="True")', launch_text)
        self.assertIn('"enforce_vslam_health": safety_enforce_vslam_health', launch_text)
        self.assertIn('DeclareLaunchArgument("safety_max_reverse_linear_mps", default_value="0.04")', launch_text)
        self.assertIn('"max_reverse_linear_mps": safety_max_reverse_linear_mps', launch_text)
        self.assertIn('"linear_deadband_mps": 0.015', launch_text)
        self.assertIn('"angular_deadband_radps": 0.02', launch_text)
        self.assertIn("cmd_vel_in_topic: /cmd_vel_smoothed", nav2_text)
        self.assertIn("cmd_vel_out_topic: /sn15/collision_cmd_vel", nav2_text)
        self.assertIn("enable_stamped_cmd_vel: false", nav2_text)
        self.assertIn("source_timeout: 0.35", nav2_text)
        self.assertIn("base_shift_correction: false", nav2_text)
        self.assertIn("FootprintStop:", nav2_text)
        self.assertIn("ForwardSlow:", nav2_text)
        self.assertIn("FootprintApproach:", nav2_text)
        self.assertIn("type: polygon", nav2_text)
        self.assertNotIn("FrontCornerStop:", nav2_text)
        self.assertNotIn("polygons: [FootprintStop, FrontCornerStop", nav2_text)
        self.assertIn('points: "[[0.65, 0.34], [0.65, -0.34], [-0.34, -0.34], [-0.34, 0.34]]"', nav2_text)
        self.assertIn('points: "[[1.20, 0.55], [1.20, -0.55], [0.25, -0.55], [0.25, 0.55]]"', nav2_text)
        self.assertIn("min_points: 4", nav2_text)
        self.assertIn("min_points: 6", nav2_text)
        self.assertIn("slowdown_ratio: 0.35", nav2_text)
        self.assertIn("topic: /oak/rgbd/scan", nav2_text)
        self.assertIn('"directional_depth_safety_enabled": True', launch_text)
        self.assertIn('"directional_depth_forward_stop_distance_m": 0.46', launch_text)
        self.assertIn('"directional_depth_forward_corridor_stop_m": 0.65', launch_text)
        self.assertIn('"directional_depth_forward_corridor_half_width_m": 0.48', launch_text)
        self.assertIn('"directional_depth_trigger_consecutive_scans": 3', launch_text)
        self.assertIn('"directional_depth_release_consecutive_scans": 6', launch_text)
        self.assertIn('("obstacle_scan", "/oak/rgbd/scan")', launch_text)
        self.assertIn('"ultrasonic_safety_enabled": True', launch_text)
        self.assertIn('"ultrasonic_stop_distance_m": 0.45', launch_text)
        self.assertIn('"ultrasonic_default_min_range_m": 0.03', launch_text)
        self.assertIn('"ultrasonic_default_max_range_m": 4.0', launch_text)
        self.assertIn('"ultrasonic_stale_blocks_forward": False', launch_text)
        self.assertIn('("ultrasonic_front_left", "/sn15/ultrasonic/front_left")', launch_text)
        self.assertIn('("ultrasonic_front_center", "/sn15/ultrasonic/front_center")', launch_text)
        self.assertIn('("ultrasonic_front_right", "/sn15/ultrasonic/front_right")', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_ultrasonic_serial_bridge", default_value="True")', launch_text)
        self.assertIn('DeclareLaunchArgument(\n                "ultrasonic_serial_port"', launch_text)
        self.assertIn('executable="sn15_ultrasonic_serial_bridge"', launch_text)
        self.assertIn("use_collision_detection: true", controller_section)
        self.assertIn("max_allowed_time_to_collision_up_to_carrot: 1.0", controller_section)

    def test_controller_uses_vslam_odometry_for_closed_loop_tracking(self) -> None:
        nav2_text = NAV2_CONFIG.read_text()
        controller_section = nav2_text.split("controller_server:", 1)[1].split("planner_server:", 1)[0]

        self.assertIn("odom_topic: /sn15_vslam_gate/odometry", controller_section)

    def test_vslam_gate_republishes_short_horizon_tf_for_nav2_message_filters(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        gate_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "sn15_bringup" / "vslam_gate.py").read_text()

        self.assertIn('"tf_republish_period_s": 0.05', launch_text)
        self.assertIn('"max_tf_republish_age_s": 0.75', launch_text)
        self.assertIn('"republish_held_odometry": True', launch_text)
        self.assertIn('"pure_rotation_max_xy_drift_m": 0.08', launch_text)
        self.assertIn('("cmd_vel", "/sn15/safe_cmd_vel")', launch_text)
        self.assertIn("self.create_timer(tf_republish_period_s, self._on_tf_republish_timer)", gate_text)
        self.assertIn("self._publish_trusted_odometry_and_tf(msg, restamp=True)", gate_text)
        self.assertIn("min(\n            float(self.get_parameter(\"max_tf_republish_age_s\").value),", gate_text)
        self.assertIn("self.config.max_odom_age_s", gate_text)
        self.assertIn("_suppress_pure_rotation_xy_drift", gate_text)
        self.assertIn("suppressed_rotation_translation_count", gate_text)

    def test_global_planner_uses_smac_2d_for_smoothed_followable_paths(self) -> None:
        nav2_text = NAV2_CONFIG.read_text()
        planner_section = nav2_text.split("planner_server:", 1)[1].split("behavior_server:", 1)[0]

        self.assertIn("plugin: nav2_smac_planner::SmacPlanner2D", planner_section)
        self.assertIn("cost_travel_multiplier: 2.0", planner_section)
        self.assertIn("use_final_approach_orientation: true", planner_section)
        self.assertIn("smoother:", planner_section)
        self.assertIn("do_refinement: true", planner_section)
        self.assertNotIn("nav2_navfn_planner::NavfnPlanner", planner_section)

    def test_depth_costmaps_use_nvblox_not_raw_scan_marking(self) -> None:
        nav2_text = NAV2_CONFIG.read_text()
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn("plugins: [nvblox_layer, denoise_layer, inflation_layer]", nav2_text)
        self.assertIn("plugins: [static_layer, denoise_layer, inflation_layer]", nav2_text)
        self.assertIn("plugin: nvblox::nav2::NvbloxCostmapLayer", nav2_text)
        self.assertIn("plugin: nav2_costmap_2d::DenoiseLayer", nav2_text)
        self.assertIn("minimal_group_size: 4", nav2_text)
        self.assertIn('executable="sn15_depth_obstacle_scan"', launch_text)
        self.assertIn('("obstacle_scan", "/oak/rgbd/scan")', launch_text)
        self.assertIn("collision_monitor:", nav2_text)
        self.assertIn("topic: /oak/rgbd/scan", nav2_text)
        self.assertNotIn("plugin: nav2_costmap_2d::ObstacleLayer", nav2_text)
        self.assertNotIn("observation_sources: depth_scan", nav2_text)
        self.assertNotIn("data_type: LaserScan", nav2_text)
        self.assertLess(
            nav2_text.index("nvblox_layer:\n        plugin: nvblox::nav2::NvbloxCostmapLayer"),
            nav2_text.index("denoise_layer:\n        plugin: nav2_costmap_2d::DenoiseLayer"),
        )

    def test_nav2_controller_has_explicit_checker_selection_and_transient_failure_tolerance(self) -> None:
        nav2_text = NAV2_CONFIG.read_text()

        self.assertIn("progress_checker_plugins: [progress_checker]", nav2_text)
        self.assertIn("goal_checker_plugins: [goal_checker, precise_home_goal_checker]", nav2_text)
        self.assertIn("failure_tolerance: 1.5", nav2_text)
        self.assertIn("rotate_to_heading_once: true", nav2_text)
        self.assertIn("regulated_linear_scaling_min_speed: 0.10", nav2_text)

    def test_non_circular_robot_inflation_radius_matches_smac_recommendation(self) -> None:
        nav2_text = NAV2_CONFIG.read_text()

        self.assertGreaterEqual(nav2_text.count("inflation_radius: 0.45"), 2)
        self.assertIn("cost_scaling_dist: 0.35", nav2_text)

    def test_nav2_exploration_uses_production_bt_and_unknown_aware_costmap(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        nav2_text = NAV2_CONFIG.read_text()
        setup_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "setup.py").read_text()
        bt_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "behavior_trees" / "sn15_replanning_with_backtrack.xml").read_text()

        self.assertIn("sn15_replanning_with_backtrack.xml", setup_text)
        self.assertIn("sn15_replanning_with_backtrack.xml", nav2_text)
        self.assertIn("behavior_plugins: [backup, wait]", nav2_text)
        self.assertIn("plugin: nav2_behaviors::BackUp", nav2_text)
        self.assertIn("track_unknown_space: true", nav2_text)
        self.assertIn('package="nav2_map_server"', launch_text)
        self.assertIn('executable="map_server"', launch_text)
        self.assertIn('executable="sn15_manual_teleop_relay"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_static_map_server", default_value="True")', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_map_odom_anchor", default_value="True")', launch_text)
        self.assertIn('"map_odom_anchor_path"', launch_text)
        self.assertIn('"static_map_yaml"', launch_text)
        self.assertIn('("map", "/sn15/static_map")', launch_text)
        self.assertIn('executable="sn15_map_odom_anchor"', launch_text)
        self.assertIn('DeclareLaunchArgument("assume_start_at_saved_home", default_value="True")', launch_text)
        self.assertIn('DeclareLaunchArgument("startup_pose_source", default_value="saved_home")', launch_text)
        self.assertIn('"initialize_from_persisted_map_base": assume_start_at_saved_home', launch_text)
        self.assertIn('"startup_pose_source": startup_pose_source', launch_text)
        self.assertIn('BTCPP_format="4"', bt_text)
        self.assertIn("PathExpiringTimer", bt_text)
        self.assertIn("IsPathValid", bt_text)
        self.assertIn("WouldAControllerRecoveryHelp", bt_text)
        self.assertIn('"initialpose_topic": "/initialpose"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_robot_footprint_marker", default_value="True")', launch_text)
        self.assertIn('executable="sn15_robot_footprint_marker"', launch_text)
        self.assertIn('"/sn15/robot_footprint_marker"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_rviz_teleop", default_value="True")', launch_text)
        self.assertIn('DeclareLaunchArgument("manual_teleop_cmd_vel_topic", default_value="/sn15/manual_cmd_vel")', launch_text)
        self.assertIn('DeclareLaunchArgument("manual_teleop_linear_speed_mps", default_value="0.08")', launch_text)
        self.assertIn('DeclareLaunchArgument("manual_teleop_angular_speed_radps", default_value="0.16")', launch_text)
        self.assertIn('DeclareLaunchArgument("manual_teleop_command_timeout_s", default_value="0.80")', launch_text)
        self.assertIn('DeclareLaunchArgument("safety_gate_cmd_vel_in_topic", default_value="/sn15/collision_cmd_vel")', launch_text)
        self.assertIn('"cmd_vel_topic": manual_teleop_cmd_vel_topic', launch_text)
        self.assertIn('"linear_speed_mps": manual_teleop_linear_speed_mps', launch_text)
        self.assertIn('"angular_speed_radps": manual_teleop_angular_speed_radps', launch_text)
        self.assertIn('"command_timeout_s": manual_teleop_command_timeout_s', launch_text)
        self.assertIn('("cmd_vel_in", safety_gate_cmd_vel_in_topic)', launch_text)
        self.assertIn("static_layer:", nav2_text)
        self.assertIn("plugin: nav2_costmap_2d::StaticLayer", nav2_text)
        self.assertIn("map_topic: /sn15/static_map", nav2_text)
        self.assertIn("map_subscribe_transient_local: true", nav2_text)
        self.assertIn("subscribe_to_updates: false", nav2_text)
        self.assertIn("rolling_window: false", nav2_text)
        self.assertIn('executable="sn15_exploration_mission"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_exploration_mission", default_value="False")', launch_text)
        self.assertIn('DeclareLaunchArgument("exploration_confirm", default_value="")', launch_text)
        self.assertIn('"confirm": exploration_confirm', launch_text)
        self.assertIn('"frontier_min_cluster_cells": 3', launch_text)
        self.assertIn("exploration_mission,", launch_text)
        self.assertIn('<BackUp backup_dist="0.30" backup_speed="0.035" time_allowance="12"/>', bt_text)
        self.assertNotIn("<Spin", bt_text)
        self.assertIn("lifecycle_manager_static_map", launch_text)
        self.assertIn('"node_names": ["map_server"]', launch_text)
        self.assertIn('executable="sn15_lifecycle_active_guard"', launch_text)
        self.assertIn('"target_node": "/map_server"', launch_text)

    def test_navigation_uses_nvidia_nvblox_costmap_layer_by_default(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        nav2_text = NAV2_CONFIG.read_text()
        package_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "package.xml").read_text()
        setup_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "setup.py").read_text()
        nvblox_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "config" / "sn15_nvblox.yaml").read_text()

        self.assertIn("<exec_depend>isaac_ros_nvblox</exec_depend>", package_text)
        self.assertIn("<exec_depend>nvblox_ros</exec_depend>", package_text)
        self.assertIn("<exec_depend>nvblox_nav2</exec_depend>", package_text)
        self.assertIn("config/sn15_nvblox.yaml", setup_text)
        self.assertIn('DeclareLaunchArgument("enable_nvblox_perception", default_value="True")', launch_text)
        self.assertIn('DeclareLaunchArgument(\n                "nvblox_params"', launch_text)
        self.assertIn('name="sn15_nvblox_container"', launch_text)
        self.assertIn('name="nvblox_node"', launch_text)
        self.assertIn('package="nvblox_ros"', launch_text)
        self.assertIn('plugin="nvblox::NvbloxNode"', launch_text)
        self.assertIn('("camera_0/depth/image", "/oak/stereo/image_raw")', launch_text)
        self.assertIn('("camera_0/depth/camera_info", "/oak/stereo/camera_info")', launch_text)
        self.assertIn("nvblox_layer:", nav2_text)
        self.assertIn("plugin: nvblox::nav2::NvbloxCostmapLayer", nav2_text)
        self.assertIn("nvblox_map_slice_topic: /nvblox_node/static_map_slice", nav2_text)
        self.assertIn("convert_to_binary_costmap: true", nav2_text)
        self.assertIn("use_depth: true", nvblox_text)
        self.assertIn("use_color: false", nvblox_text)
        self.assertIn("use_lidar: false", nvblox_text)
        self.assertIn("do_depth_preprocessing: false", nvblox_text)
        self.assertIn("esdf_slice_min_height: 0.02", nvblox_text)
        self.assertIn("esdf_slice_max_height: 1.20", nvblox_text)

    def test_coverage_sweep_uses_nav2_velocity_smoother_before_collision_monitor(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        package_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "package.xml").read_text()

        self.assertIn("<exec_depend>nav2_velocity_smoother</exec_depend>", package_text)
        self.assertIn('package="nav2_velocity_smoother"', launch_text)
        self.assertIn('executable="velocity_smoother"', launch_text)
        self.assertIn('name="sn15_coverage_velocity_smoother"', launch_text)
        self.assertIn('name="lifecycle_manager_coverage_velocity_smoother"', launch_text)
        self.assertIn('"node_names": ["sn15_coverage_velocity_smoother"]', launch_text)
        self.assertIn('("cmd_vel", "/sn15/coverage_cmd_vel")', launch_text)
        self.assertIn('("cmd_vel_smoothed", "/cmd_vel_smoothed")', launch_text)
        self.assertIn('"cmd_vel_topic": "/sn15/coverage_cmd_vel"', launch_text)
        self.assertIn("cmd_vel_in_topic: /cmd_vel_smoothed", NAV2_CONFIG.read_text())

    def test_oak_hardware_depth_is_default_and_gpu_stereo_depth_is_optional(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('DeclareLaunchArgument("enable_ess_depth", default_value="False")', launch_text)
        self.assertIn('DeclareLaunchArgument("depth_obstacle_depth_topic", default_value="/oak/stereo/image_raw")', launch_text)
        self.assertIn('DeclareLaunchArgument("depth_obstacle_camera_info_topic", default_value="/oak/stereo/camera_info")', launch_text)
        self.assertIn('name="sn15_ess_depth_container"', launch_text)
        self.assertIn('plugin="nvidia::isaac_ros::stereo_image_proc::DisparityNode"', launch_text)
        self.assertIn('executable="sn15_disparity_baseline_patch"', launch_text)
        self.assertIn('("disparity_in", "/sn15_ess/disparity_raw")', launch_text)
        self.assertIn('("disparity_out", "/sn15_ess/disparity")', launch_text)
        self.assertIn('("depth_out", "/sn15_ess/depth")', launch_text)
        self.assertIn('"backend": "CUDA"', launch_text)
        self.assertIn('"confidence_threshold": 32767', launch_text)
        self.assertIn('executable="sn15_camera_info_sanitizer"', launch_text)
        self.assertIn('("camera_info", "/sn15_ess/left/camera_info_sanitized")', launch_text)
        self.assertIn('("camera_info", "/sn15_ess/right/camera_info_sanitized")', launch_text)
        self.assertIn('("resize/image", "/sn15_ess/left/image_rect")', launch_text)
        self.assertIn('"encoding_desired": "bgr8"', launch_text)
        self.assertIn('executable="sn15_stereo_timestamp_sync"', launch_text)
        self.assertIn('("left_image_out", "/sn15_ess/synced/left/image_rect")', launch_text)
        self.assertIn('("left/image_rect", "/sn15_ess/synced/left/image_rect")', launch_text)
        self.assertIn('DeclareLaunchArgument("ess_input_layer_width", default_value="480")', launch_text)
        self.assertIn('DeclareLaunchArgument("ess_input_layer_height", default_value="288")', launch_text)

    def test_coverage_sweep_is_camera_imu_guarded_and_explicitly_confirmed(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('executable="sn15_coverage_sweep"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_coverage_sweep", default_value="False")', launch_text)
        self.assertIn('DeclareLaunchArgument("coverage_sweep_confirm", default_value="")', launch_text)
        self.assertIn('"confirm": coverage_sweep_confirm', launch_text)
        self.assertIn('"output_dir": coverage_sweep_output_dir', launch_text)
        self.assertIn('"cmd_vel_topic": "/sn15/coverage_cmd_vel"', launch_text)
        self.assertIn('"segment_distance_m": 3.0', launch_text)
        self.assertIn('"turn_on_segment_distance": False', launch_text)
        self.assertIn('"min_front_clearance_m": 0.80', launch_text)
        self.assertIn('"min_turn_clearance_m": 0.45', launch_text)
        self.assertIn('"turn_until_front_clear": True', launch_text)
        self.assertIn('"min_clear_turn_angle_rad": 0.25', launch_text)
        self.assertIn('"max_depth_health_age_s": 0.75', launch_text)
        self.assertIn('"safety_filter_grace_s": 5.0', launch_text)
        self.assertIn('"escape_reverse_enabled": True', launch_text)
        self.assertIn('"escape_after_short_turns": 3', launch_text)
        self.assertIn('"escape_reverse_distance_m": 0.35', launch_text)
        self.assertIn('"escape_reverse_timeout_s": 20.0', launch_text)
        self.assertIn('"max_escape_recovery_cycles": 2', launch_text)
        self.assertIn('"breadcrumb_spacing_m": 0.25', launch_text)
        self.assertIn('"backtrack_distance_m": 0.90', launch_text)

    def test_nav2_velocity_conditioning_reduces_command_chatter(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        nav2_text = NAV2_CONFIG.read_text()

        self.assertIn("min_x_velocity_threshold: 0.015", nav2_text)
        self.assertIn("min_theta_velocity_threshold: 0.01", nav2_text)
        self.assertIn("use_velocity_scaled_lookahead_dist: false", nav2_text)
        self.assertIn("use_fixed_curvature_lookahead: true", nav2_text)
        self.assertIn("controller_frequency: 12.0", nav2_text)
        self.assertIn("angular_dist_threshold: 0.80", nav2_text)
        self.assertIn("angular_disengage_threshold: 0.35", nav2_text)
        self.assertIn("forward_sampling_distance: 0.45", nav2_text)
        self.assertIn("lookahead_dist: 0.45", nav2_text)
        self.assertIn("curvature_lookahead_dist: 0.45", nav2_text)
        self.assertIn("max_accel: [0.18, 0.0, 0.35]", nav2_text)
        self.assertIn("max_decel: [-0.22, 0.0, -0.45]", nav2_text)
        self.assertIn("smoothing_frequency: 20.0", nav2_text)
        self.assertIn("deadband_velocity: [0.015, 0.0, 0.0]", nav2_text)
        self.assertIn("velocity_timeout: 0.5", nav2_text)
        self.assertIn('"backtrack_timeout_s": 35.0', launch_text)

    def test_learned_freespace_adapter_is_explicitly_enabled(self) -> None:
        launch_text = LAUNCH_FILE.read_text()

        self.assertIn('executable="sn15_learned_freespace_scan"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_learned_freespace_scan", default_value="False")', launch_text)
        self.assertIn('DeclareLaunchArgument("learned_freespace_grid_topic", default_value="/freespace_segmentation/occupancy_grid")', launch_text)
        self.assertIn('DeclareLaunchArgument("navigation_perception_topic", default_value="/oak/rgbd/scan")', launch_text)
        self.assertIn('("scan", "/sn15/learned_freespace/scan")', launch_text)
        self.assertIn('"unknown_is_obstacle": False', launch_text)

    def test_isaac_vslam_uses_installed_parameter_names(self) -> None:
        config_text = VSLAM_CONFIG.read_text()

        launch_text = LAUNCH_FILE.read_text()

        self.assertIn("tracking_mode: 1", config_text)
        self.assertIn('DeclareLaunchArgument("vslam_tracking_mode", default_value="1")', launch_text)
        self.assertNotIn("enable_imu_fusion", config_text)
        self.assertIn("enable_image_denoising: false", config_text)
        self.assertIn("sync_matching_threshold_ms: 8.0", config_text)
        self.assertNotIn("denoise_input_images", config_text)
