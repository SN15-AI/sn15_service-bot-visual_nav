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
        self.assertIn("ess_depth,\n                                    disparity_baseline_patch,\n                                    depth_scan_projector,", launch_text)
        self.assertIn(
            "coverage_velocity_smoother,\n                                    coverage_velocity_smoother_lifecycle,\n                                    collision_monitor,",
            launch_text,
        )
        self.assertIn("collision_monitor,\n                                    collision_monitor_lifecycle,\n                                    nav2,", launch_text)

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
        self.assertNotIn("i_usb_speed: SUPER_PLUS", config_text)
        self.assertIn("i_enable_sync: false", config_text)
        self.assertIn("i_enable_diagnostics: false", config_text)
        self.assertIn("i_fps: 15.0", config_text)
        self.assertIn("i_sync_threshold: 60", config_text)
        self.assertIn("i_sync_attempts: 20", config_text)
        self.assertIn("i_acc_freq: 250", config_text)
        self.assertIn("i_gyro_freq: 250", config_text)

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

    def test_collision_monitor_is_between_cmd_vel_and_safety_gate(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        nav2_text = NAV2_CONFIG.read_text()

        self.assertIn('package="nav2_collision_monitor"', launch_text)
        self.assertIn('executable="collision_monitor"', launch_text)
        self.assertIn('name="lifecycle_manager_collision_monitor"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_collision_monitor", default_value="True")', launch_text)
        self.assertIn('("cmd_vel_in", "/sn15/collision_cmd_vel")', launch_text)
        self.assertIn('"enforce_vslam_health": True', launch_text)
        self.assertIn("cmd_vel_in_topic: /cmd_vel", nav2_text)
        self.assertIn("cmd_vel_out_topic: /sn15/collision_cmd_vel", nav2_text)
        self.assertIn("source_timeout: 0.80", nav2_text)
        self.assertIn("base_shift_correction: false", nav2_text)
        self.assertIn("FootprintStop:", nav2_text)
        self.assertIn("ForwardSlow:", nav2_text)
        self.assertIn("type: polygon", nav2_text)
        self.assertIn("points: [0.95, 0.36, 0.95, -0.36, 0.30, -0.36, 0.30, 0.36]", nav2_text)
        self.assertIn("max_points: 12", nav2_text)
        self.assertIn("slowdown_ratio: 0.60", nav2_text)
        self.assertIn("topic: /oak/rgbd/scan", nav2_text)

    def test_nav2_exploration_uses_production_bt_and_unknown_aware_costmap(self) -> None:
        launch_text = LAUNCH_FILE.read_text()
        nav2_text = NAV2_CONFIG.read_text()
        setup_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "setup.py").read_text()
        bt_text = (REPO_ROOT / "ros2_ws" / "src" / "sn15_bringup" / "behavior_trees" / "sn15_replanning_with_backtrack.xml").read_text()

        self.assertIn("sn15_replanning_with_backtrack.xml", setup_text)
        self.assertIn("sn15_replanning_with_backtrack.xml", nav2_text)
        self.assertIn("behavior_plugins: [backup, wait]", nav2_text)
        self.assertIn("plugin: nav2_behaviors/BackUp", nav2_text)
        self.assertIn("track_unknown_space: true", nav2_text)
        self.assertIn('executable="sn15_exploration_mission"', launch_text)
        self.assertIn('DeclareLaunchArgument("enable_exploration_mission", default_value="False")', launch_text)
        self.assertIn('DeclareLaunchArgument("exploration_confirm", default_value="")', launch_text)
        self.assertIn('"confirm": exploration_confirm', launch_text)
        self.assertIn('"frontier_min_cluster_cells": 3', launch_text)
        self.assertIn("exploration_mission,", launch_text)
        self.assertIn('<BackUp backup_dist="0.30" backup_speed="0.035" time_allowance="12"/>', bt_text)
        self.assertNotIn("<Spin", bt_text)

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
        self.assertIn('("cmd_vel_smoothed", "/cmd_vel")', launch_text)
        self.assertIn('"cmd_vel_topic": "/sn15/coverage_cmd_vel"', launch_text)
        self.assertIn(
            "coverage_velocity_smoother,\n                                    coverage_velocity_smoother_lifecycle,\n                                    collision_monitor,",
            launch_text,
        )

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

        self.assertIn("enable_imu_fusion: true", config_text)
        self.assertIn('DeclareLaunchArgument("vslam_enable_imu_fusion", default_value="True")', launch_text)
        self.assertIn("enable_image_denoising: false", config_text)
        self.assertIn("sync_matching_threshold_ms: 8.0", config_text)
        self.assertNotIn("denoise_input_images", config_text)
