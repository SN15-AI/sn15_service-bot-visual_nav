from __future__ import annotations

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

from sn15_bringup.gpu_preflight_core import validate_cuda_preflight


def _cuda_preflight(context, *args, **kwargs):
    require_cuda = LaunchConfiguration("require_cuda").perform(context).lower() in ["true", "1", "yes"]
    if require_cuda:
        validate_cuda_preflight()
    return []


def _shutdown_once_factory():
    state = {"requested": False}

    def _shutdown_once(context, *, reason: str, **kwargs):
        if state["requested"]:
            return [LogInfo(msg=f"shutdown already requested; ignoring later exit: {reason}")]
        state["requested"] = True
        return [LogInfo(msg=f"{reason}; shutting down launch"), EmitEvent(event=Shutdown(reason=reason))]

    return _shutdown_once


def generate_launch_description() -> LaunchDescription:
    shutdown_once = _shutdown_once_factory()
    fastdds_no_shm_profile = PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "fastdds_no_shm.xml"])
    oakd_params = LaunchConfiguration("oakd_params")
    isaac_vslam_params = LaunchConfiguration("isaac_vslam_params")
    nav2_params = LaunchConfiguration("nav2_params")
    use_nav2 = LaunchConfiguration("use_nav2")
    real_drive = LaunchConfiguration("real_drive")
    arm_token = LaunchConfiguration("arm_token")
    drive_confirm = LaunchConfiguration("drive_confirm")
    enable_round_trip_mission = LaunchConfiguration("enable_round_trip_mission")
    mission_confirm = LaunchConfiguration("mission_confirm")
    enable_exploration_mission = LaunchConfiguration("enable_exploration_mission")
    exploration_confirm = LaunchConfiguration("exploration_confirm")
    use_rviz = LaunchConfiguration("use_rviz")
    enable_run_recorder = LaunchConfiguration("enable_run_recorder")
    recorder_output_dir = LaunchConfiguration("recorder_output_dir")
    oak_enable_color = LaunchConfiguration("oak_enable_color")
    oak_enable_pointcloud = LaunchConfiguration("oak_enable_pointcloud")
    recorder_record_images = LaunchConfiguration("recorder_record_images")
    drive_startup_delay_s = LaunchConfiguration("drive_startup_delay_s")
    oak_startup_delay_s = LaunchConfiguration("oak_startup_delay_s")
    vslam_startup_delay_s = LaunchConfiguration("vslam_startup_delay_s")
    vslam_enable_imu_fusion = LaunchConfiguration("vslam_enable_imu_fusion")
    vslam_enable_image_denoising = LaunchConfiguration("vslam_enable_image_denoising")
    enable_mapping_sweep = LaunchConfiguration("enable_mapping_sweep")
    mapping_sweep_confirm = LaunchConfiguration("mapping_sweep_confirm")
    mapping_sweep_leg_distance_m = LaunchConfiguration("mapping_sweep_leg_distance_m")
    enable_coverage_sweep = LaunchConfiguration("enable_coverage_sweep")
    coverage_sweep_confirm = LaunchConfiguration("coverage_sweep_confirm")
    coverage_sweep_output_dir = LaunchConfiguration("coverage_sweep_output_dir")
    coverage_sweep_max_duration_s = LaunchConfiguration("coverage_sweep_max_duration_s")
    coverage_sweep_max_total_distance_m = LaunchConfiguration("coverage_sweep_max_total_distance_m")
    coverage_sweep_startup_delay_s = LaunchConfiguration("coverage_sweep_startup_delay_s")
    enable_learned_freespace_scan = LaunchConfiguration("enable_learned_freespace_scan")
    learned_freespace_grid_topic = LaunchConfiguration("learned_freespace_grid_topic")
    navigation_perception_topic = LaunchConfiguration("navigation_perception_topic")
    navigation_perception_type = LaunchConfiguration("navigation_perception_type")
    enable_ess_depth = LaunchConfiguration("enable_ess_depth")
    ess_engine_file_path = LaunchConfiguration("ess_engine_file_path")
    ess_threshold = LaunchConfiguration("ess_threshold")
    ess_input_layer_width = LaunchConfiguration("ess_input_layer_width")
    ess_input_layer_height = LaunchConfiguration("ess_input_layer_height")
    depth_obstacle_depth_topic = LaunchConfiguration("depth_obstacle_depth_topic")
    depth_obstacle_camera_info_topic = LaunchConfiguration("depth_obstacle_camera_info_topic")
    enable_collision_monitor = LaunchConfiguration("enable_collision_monitor")

    depthai_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("depthai_ros_driver_v3"), "launch", "driver.launch.py"])
        ),
        launch_arguments={
            "params_file": oakd_params,
            "name": "oak",
            "parent_frame": "base_link",
            "camera_model": "OAK-D-PRO",
            "cam_pos_x": "0.26",
            "cam_pos_y": "-0.01",
            "cam_pos_z": "0.45",
            "cam_roll": "0.0",
            "cam_pitch": "0.0",
            "cam_yaw": "0.0",
            "publish_tf_from_calibration": "true",
            "imu_from_descr": "true",
            "pointcloud.enable": oak_enable_pointcloud,
            "enable_color": oak_enable_color,
            "enable_depth": "true",
            "enable_infra1": "true",
            "enable_infra2": "true",
            "use_rviz": "false",
            "depth_module.depth_profile": "640,400,15",
            "depth_module.infra_profile": "640,400,15",
            "rgb_camera.color_profile": "320,200,5",
        }.items(),
    )

    visual_slam = ComposableNodeContainer(
        name="visual_slam_launch_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        output="screen",
        composable_node_descriptions=[
            ComposableNode(
                package="isaac_ros_image_proc",
                plugin="nvidia::isaac_ros::image_proc::ImageFormatConverterNode",
                name="sn15_left_mono_converter",
                parameters=[{"encoding_desired": "mono8", "image_width": 640, "image_height": 400}],
                remappings=[
                    ("image_raw", "/oak/left/image_raw"),
                    ("image", "/sn15_vslam/left/image_mono"),
                ],
            ),
            ComposableNode(
                package="isaac_ros_image_proc",
                plugin="nvidia::isaac_ros::image_proc::ImageFormatConverterNode",
                name="sn15_right_mono_converter",
                parameters=[{"encoding_desired": "mono8", "image_width": 640, "image_height": 400}],
                remappings=[
                    ("image_raw", "/oak/right/image_raw"),
                    ("image", "/sn15_vslam/right/image_mono"),
                ],
            ),
            ComposableNode(
                name="visual_slam_node",
                package="isaac_ros_visual_slam",
                plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
                parameters=[
                    isaac_vslam_params,
                    {
                        "enable_imu_fusion": vslam_enable_imu_fusion,
                        "enable_image_denoising": vslam_enable_image_denoising,
                    },
                ],
                remappings=[
                    ("visual_slam/image_0", "/sn15_vslam/left/image_mono"),
                    ("visual_slam/camera_info_0", "/oak/left/camera_info"),
                    ("visual_slam/image_1", "/sn15_vslam/right/image_mono"),
                    ("visual_slam/camera_info_1", "/oak/right/camera_info"),
                    ("visual_slam/imu", "/oak/imu/data"),
                ],
            )
        ],
    )

    vslam_gate = Node(
        package="sn15_bringup",
        executable="sn15_vslam_gate",
        name="sn15_vslam_gate",
        output="screen",
        parameters=[
            {
                "odom_frame": "odom",
                "base_frame": "base_link",
                "max_odom_age_s": 0.50,
                "require_success_status": True,
                "required_consecutive_valid": 5,
                "max_valid_linear_speed_mps": 0.75,
                "max_valid_angular_speed_radps": 1.5,
                "max_valid_position_jump_m": 0.35,
                "health_period_s": 0.1,
            }
        ],
        remappings=[
            ("raw_odometry", "/visual_slam/tracking/odometry"),
            ("status", "/visual_slam/status"),
            ("odometry", "/sn15_vslam_gate/odometry"),
            ("health", "/sn15_vslam_gate/health"),
        ],
    )

    left_ess_camera_info_sanitizer = Node(
        package="sn15_bringup",
        executable="sn15_camera_info_sanitizer",
        name="sn15_left_ess_camera_info_sanitizer",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ess_depth, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[{"max_distortion_coefficients": 8}],
        remappings=[
            ("camera_info_in", "/oak/left/camera_info"),
            ("camera_info_out", "/sn15_ess/left/camera_info_sanitized"),
        ],
    )

    right_ess_camera_info_sanitizer = Node(
        package="sn15_bringup",
        executable="sn15_camera_info_sanitizer",
        name="sn15_right_ess_camera_info_sanitizer",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ess_depth, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[{"max_distortion_coefficients": 8}],
        remappings=[
            ("camera_info_in", "/oak/right/camera_info"),
            ("camera_info_out", "/sn15_ess/right/camera_info_sanitized"),
        ],
    )

    ess_stereo_timestamp_sync = Node(
        package="sn15_bringup",
        executable="sn15_stereo_timestamp_sync",
        name="sn15_ess_stereo_timestamp_sync",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ess_depth, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[{"max_delta_ms": 12.0, "queue_size": 30}],
        remappings=[
            ("left_image_in", "/sn15_ess/left/image_rect"),
            ("right_image_in", "/sn15_ess/right/image_rect"),
            ("left_camera_info_in", "/sn15_ess/left/camera_info_rect"),
            ("right_camera_info_in", "/sn15_ess/right/camera_info_rect"),
            ("left_image_out", "/sn15_ess/synced/left/image_rect"),
            ("right_image_out", "/sn15_ess/synced/right/image_rect"),
            ("left_camera_info_out", "/sn15_ess/synced/left/camera_info_rect"),
            ("right_camera_info_out", "/sn15_ess/synced/right/camera_info_rect"),
        ],
    )

    ess_depth = ComposableNodeContainer(
        name="sn15_ess_depth_container",
        namespace="sn15_ess",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ess_depth, "'.lower() in ['true', '1', 'yes']"])),
        composable_node_descriptions=[
            ComposableNode(
                package="isaac_ros_image_proc",
                plugin="nvidia::isaac_ros::image_proc::ResizeNode",
                name="left_resize",
                parameters=[
                    {
                        "output_width": ess_input_layer_width,
                        "output_height": ess_input_layer_height,
                        "keep_aspect_ratio": False,
                        "encoding_desired": "bgr8",
                    }
                ],
                remappings=[
                    ("image", "/oak/left/image_raw"),
                    ("camera_info", "/sn15_ess/left/camera_info_sanitized"),
                    ("resize/image", "/sn15_ess/left/image_rect"),
                    ("resize/camera_info", "/sn15_ess/left/camera_info_rect"),
                ],
            ),
            ComposableNode(
                package="isaac_ros_image_proc",
                plugin="nvidia::isaac_ros::image_proc::ResizeNode",
                name="right_resize",
                parameters=[
                    {
                        "output_width": ess_input_layer_width,
                        "output_height": ess_input_layer_height,
                        "keep_aspect_ratio": False,
                        "encoding_desired": "bgr8",
                    }
                ],
                remappings=[
                    ("image", "/oak/right/image_raw"),
                    ("camera_info", "/sn15_ess/right/camera_info_sanitized"),
                    ("resize/image", "/sn15_ess/right/image_rect"),
                    ("resize/camera_info", "/sn15_ess/right/camera_info_rect"),
                ],
            ),
            ComposableNode(
                package="isaac_ros_stereo_image_proc",
                plugin="nvidia::isaac_ros::stereo_image_proc::DisparityNode",
                name="cuda_sgm_disparity",
                parameters=[
                    {
                        "backend": "CUDA",
                        "max_disparity": 256.0,
                        "confidence_threshold": 32767,
                        "window_size": 7,
                        "num_passes": 2,
                        "p1": 8,
                        "p2": 120,
                        "p2_alpha": 1,
                    }
                ],
                remappings=[
                    ("left/image_rect", "/sn15_ess/synced/left/image_rect"),
                    ("right/image_rect", "/sn15_ess/synced/right/image_rect"),
                    ("left/camera_info", "/sn15_ess/synced/left/camera_info_rect"),
                    ("right/camera_info", "/sn15_ess/synced/right/camera_info_rect"),
                    ("disparity", "/sn15_ess/disparity_raw"),
                    ("/disparity", "/sn15_ess/disparity_raw"),
                    ("camera_info", "/sn15_ess/camera_info"),
                    ("/camera_info", "/sn15_ess/camera_info"),
                ],
            ),
        ],
    )

    disparity_baseline_patch = Node(
        package="sn15_bringup",
        executable="sn15_disparity_baseline_patch",
        name="sn15_disparity_baseline_patch",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ess_depth, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "fallback_baseline_m": 0.075,
                "min_valid_baseline_m": 0.01,
                "max_valid_baseline_m": 0.20,
            }
        ],
        remappings=[
            ("disparity_in", "/sn15_ess/disparity_raw"),
            ("left_camera_info", "/sn15_ess/left/camera_info_rect"),
            ("right_camera_info", "/sn15_ess/right/camera_info_rect"),
            ("disparity_out", "/sn15_ess/disparity"),
            ("depth_out", "/sn15_ess/depth"),
        ],
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])
        ),
        condition=IfCondition(PythonExpression(["'", use_nav2, "'.lower() in ['true', '1', 'yes']"])),
        launch_arguments={
            "params_file": nav2_params,
            "use_sim_time": "False",
            "autostart": "True",
            "use_composition": "False",
            "use_respawn": "False",
        }.items(),
    )

    depth_scan_projector = Node(
        package="sn15_bringup",
        executable="sn15_depth_obstacle_scan",
        name="sn15_depth_scan_projector",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "('",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']) or ('",
                    enable_mapping_sweep,
                    "'.lower() in ['true', '1', 'yes']) or ('",
                    enable_coverage_sweep,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
        parameters=[
            {
                "scan_time": 0.0667,
                "output_frame": "base_link",
                "camera_x_m": 0.26,
                "camera_y_m": -0.01,
                "camera_z_m": 0.45,
                "min_obstacle_height_m": 0.08,
                "max_obstacle_height_m": 1.20,
                "range_min_m": 0.12,
                "range_max_m": 2.5,
                "angle_min_rad": -0.95,
                "angle_max_rad": 0.95,
                "angle_increment_rad": 0.01,
                "row_stride": 3,
                "col_stride": 2,
                "self_mask_front_m": 0.34,
                "self_mask_rear_m": 0.34,
                "self_mask_half_width_m": 0.25,
                "stamp_scans_with_current_time": True,
                "stale_depth_stop_timeout_s": 0.75,
                "watchdog_publish_period_s": 0.10,
                "state_publish_period_s": 0.25,
                "min_valid_depth_points": 512,
            }
        ],
        remappings=[
            ("depth", depth_obstacle_depth_topic),
            ("depth_camera_info", depth_obstacle_camera_info_topic),
            ("scan", "/oak/rgbd/scan"),
        ],
    )

    collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_collision_monitor, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[nav2_params],
    )

    collision_monitor_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_collision_monitor",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_collision_monitor, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["collision_monitor"],
            }
        ],
    )

    coverage_velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="sn15_coverage_velocity_smoother",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_coverage_sweep, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "use_sim_time": False,
                "smoothing_frequency": 20.0,
                "scale_velocities": False,
                "feedback": "OPEN_LOOP",
                "max_velocity": [0.12, 0.0, 0.25],
                "min_velocity": [-0.08, 0.0, -0.25],
                "max_accel": [0.08, 0.0, 0.35],
                "max_decel": [-0.12, 0.0, -0.45],
                "odom_topic": "/sn15_vslam_gate/odometry",
                "odom_duration": 0.1,
                "deadband_velocity": [0.0, 0.0, 0.0],
                "velocity_timeout": 0.4,
            }
        ],
        remappings=[
            ("cmd_vel", "/sn15/coverage_cmd_vel"),
            ("cmd_vel_smoothed", "/cmd_vel"),
        ],
    )

    coverage_velocity_smoother_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_coverage_velocity_smoother",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_coverage_sweep, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["sn15_coverage_velocity_smoother"],
            }
        ],
    )

    drive_bridge = Node(
        package="sn15_bringup",
        executable="sn15_drive_bridge",
        name="sn15_drive_bridge",
        output="screen",
        parameters=[
            {
                "real_drive": real_drive,
                "arm_token": arm_token,
                "drive_confirm": drive_confirm,
                "max_linear_mps": 0.22,
                "max_angular_radps": 0.25,
                "watchdog_timeout_s": 0.30,
                "command_timeout_s": 0.25,
                "command_period_s": 0.10,
                "exit_on_fault": True,
                "wheel_base_m": 0.46,
                "max_wheel_rpm": 100,
                "min_nonzero_wheel_rpm": 4,
                "can_transport_backend": "python_can",
                "can_send_attempts": 3,
                "can_retry_delay_s": 0.005,
                "can_usb_timeout_ms": 1000,
                "can_startup_usb_timeout_ms": 1000,
                "can_batch_delay_s": 0.001,
                "can_open_settle_s": 0.05,
            }
        ],
        remappings=[("cmd_vel", "/sn15/safe_cmd_vel")],
    )

    safety_gate = Node(
        package="sn15_bringup",
        executable="sn15_safety_gate",
        name="sn15_safety_gate",
        output="screen",
        parameters=[
            {
                "watchdog_timeout_s": 0.35,
                "zero_publish_period_s": 0.05,
                "state_publish_period_s": 1.0,
                "max_linear_mps": 0.12,
                "max_angular_radps": 0.25,
                "enforce_vslam_health": True,
            }
        ],
        remappings=[
            ("cmd_vel_in", "/sn15/collision_cmd_vel"),
            ("cmd_vel_out", "/sn15/safe_cmd_vel"),
        ],
    )

    round_trip_mission = Node(
        package="sn15_bringup",
        executable="sn15_round_trip_mission",
        name="sn15_round_trip_mission",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_round_trip_mission, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "enabled": enable_round_trip_mission,
                "mission_confirm": mission_confirm,
                "frame_id": "odom",
                "home_x_m": 0.0,
                "home_y_m": 0.0,
                "home_yaw_rad": 0.0,
                "goal_x_m": 0.5,
                "goal_y_m": 0.0,
                "goal_yaw_rad": 0.0,
                "action_server": "navigate_to_pose",
                "auto_start": False,
                "server_timeout_s": 10.0,
                "require_vslam_ready": True,
                "vslam_health_timeout_s": 2.0,
                "use_current_pose_as_home": True,
                "current_pose_timeout_s": 1.0,
                "require_costmap_goal_clear": True,
                "costmap_timeout_s": 1.5,
                "costmap_goal_sample_radius_m": 0.15,
                "min_forward_goal_distance_m": 0.20,
                "forward_goal_search_step_m": 0.05,
                "lethal_cost_threshold": 253,
                "allow_unknown_costmap_goal": False,
                "footprint_half_length_m": 0.30,
                "footprint_half_width_m": 0.225,
                "footprint_padding_m": 0.02,
                "corridor_check_step_m": 0.05,
                "require_local_costmap_goal_clear": True,
                "require_navigation_supervisor_ready": True,
                "navigation_supervisor_timeout_s": 1.0,
            }
        ],
    )

    exploration_mission = Node(
        package="sn15_bringup",
        executable="sn15_exploration_mission",
        name="sn15_exploration_mission",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_exploration_mission,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        parameters=[
            {
                "enabled": enable_exploration_mission,
                "confirm": exploration_confirm,
                "auto_start": True,
                "frame_id": "odom",
                "action_server": "navigate_to_pose",
                "planner_period_s": 1.0,
                "server_timeout_s": 10.0,
                "max_goals": 30,
                "require_vslam_ready": True,
                "vslam_timeout_s": 2.0,
                "require_navigation_supervisor_ready": True,
                "navigation_supervisor_timeout_s": 2.0,
                "pose_timeout_s": 1.0,
                "costmap_timeout_s": 2.0,
                "min_goal_distance_m": 0.45,
                "max_goal_distance_m": 3.0,
                "frontier_min_cluster_cells": 3,
                "free_cost_threshold": 40,
                "max_traversable_cost": 180,
                "lethal_cost_threshold": 253,
                "failed_goal_radius_m": 0.35,
                "footprint_half_length_m": 0.30,
                "footprint_half_width_m": 0.225,
                "footprint_padding_m": 0.04,
            }
        ],
    )

    navigation_supervisor = Node(
        package="sn15_bringup",
        executable="sn15_navigation_supervisor",
        name="sn15_navigation_supervisor",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_nav2, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "vslam_health_timeout_s": 1.0,
                "perception_timeout_s": 1.5,
                "perception_topic": navigation_perception_topic,
                "perception_type": navigation_perception_type,
                "costmap_timeout_s": 1.5,
                "require_costmap": True,
                "estop_on_unready_after_ready": True,
                "period_s": 0.2,
                "state_publish_period_s": 0.5,
            }
        ],
    )

    learned_freespace_scan = Node(
        package="sn15_bringup",
        executable="sn15_learned_freespace_scan",
        name="sn15_learned_freespace_scan",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_learned_freespace_scan, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "output_frame": "base_link",
                "angle_min_rad": -1.20,
                "angle_max_rad": 1.20,
                "angle_increment_rad": 0.01,
                "range_min_m": 0.10,
                "range_max_m": 3.00,
                "occupied_threshold": 65,
                "unknown_is_obstacle": False,
                "min_occupied_cells": 1,
                "min_free_cells": 20,
                "scan_time": 0.0667,
            }
        ],
        remappings=[
            ("occupancy_grid", learned_freespace_grid_topic),
            ("scan", "/sn15/learned_freespace/scan"),
            ("state", "/sn15/learned_freespace/state"),
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_rviz, "'.lower() in ['true', '1', 'yes']"])),
        arguments=["-d", PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_live.rviz"])],
    )

    run_recorder = Node(
        package="sn15_bringup",
        executable="sn15_run_recorder",
        name="sn15_run_recorder",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_run_recorder, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "output_dir": recorder_output_dir,
                "image_topic": "/oak/rgb/image_raw",
                "image_period_s": 2.0,
                "max_image_count": 60,
                "record_images": recorder_record_images,
                "scan_topic": "/oak/rgbd/scan",
                "scan_period_s": 0.25,
                "imu_topic": "/oak/imu/data",
                "imu_period_s": 0.25,
                "odom_topic": "/sn15_vslam_gate/odometry",
                "depth_obstacle_state_topic": "/sn15_depth_scan_projector/state",
            }
        ],
    )

    mapping_sweep = Node(
        package="sn15_bringup",
        executable="sn15_mapping_sweep",
        name="sn15_mapping_sweep",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_mapping_sweep, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "enabled": enable_mapping_sweep,
                "confirm": mapping_sweep_confirm,
                "leg_distance_m": mapping_sweep_leg_distance_m,
                "linear_mps": 0.05,
                "min_front_clearance_m": 0.70,
                "front_half_angle_rad": 0.35,
                "max_duration_s": 25.0,
            }
        ],
    )

    coverage_sweep = Node(
        package="sn15_bringup",
        executable="sn15_coverage_sweep",
        name="sn15_coverage_sweep",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_coverage_sweep, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "enabled": enable_coverage_sweep,
                "confirm": coverage_sweep_confirm,
                "output_dir": coverage_sweep_output_dir,
                "cmd_vel_topic": "/sn15/coverage_cmd_vel",
                "segment_distance_m": 3.0,
                "turn_on_segment_distance": False,
                "linear_mps": 0.05,
                "angular_radps": 0.18,
                "turn_angle_rad": 1.57079632679,
                "min_front_clearance_m": 0.80,
                "min_turn_clearance_m": 0.45,
                "min_front_obstacle_bins": 5,
                "min_turn_obstacle_bins": 5,
                "turn_until_front_clear": True,
                "min_clear_turn_angle_rad": 0.25,
                "max_depth_health_age_s": 0.75,
                "drive_ack_grace_s": 0.5,
                "safety_filter_grace_s": 5.0,
                "safety_startup_grace_s": 3.0,
                "max_turn_duration_s": 22.0,
                "min_turn_progress_duration_s": 2.5,
                "min_turn_progress_yaw_rad": 0.08,
                "min_turn_progress_imu_rad": 0.08,
                "escape_reverse_enabled": True,
                "escape_after_short_turns": 3,
                "escape_short_forward_distance_m": 0.35,
                "escape_reverse_distance_m": 0.35,
                "escape_reverse_mps": 0.035,
                "escape_reverse_timeout_s": 20.0,
                "max_escape_recovery_cycles": 2,
                "breadcrumb_spacing_m": 0.25,
                "max_breadcrumbs": 80,
                "backtrack_distance_m": 0.90,
                "backtrack_mps": 0.035,
                "backtrack_timeout_s": 35.0,
                "max_duration_s": coverage_sweep_max_duration_s,
                "max_total_distance_m": coverage_sweep_max_total_distance_m,
                "max_segments": 32,
                "shutdown_on_terminal_state": True,
            }
        ],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                name="LD_LIBRARY_PATH",
                value=[
                    "/usr/local/cuda-12.2/targets/x86_64-linux/lib:",
                    EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
                ],
            ),
            SetEnvironmentVariable(name="RMW_IMPLEMENTATION", value="rmw_fastrtps_cpp"),
            SetEnvironmentVariable(name="FASTRTPS_DEFAULT_PROFILES_FILE", value=fastdds_no_shm_profile),
            SetEnvironmentVariable(name="FASTDDS_DEFAULT_PROFILES_FILE", value=fastdds_no_shm_profile),
            DeclareLaunchArgument(
                "oakd_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "oakd_pro.yaml"]),
            ),
            DeclareLaunchArgument(
                "isaac_vslam_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "isaac_vslam.yaml"]),
            ),
            DeclareLaunchArgument(
                "nav2_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "nav2_params.yaml"]),
            ),
            DeclareLaunchArgument("use_nav2", default_value="False"),
            DeclareLaunchArgument("real_drive", default_value="False"),
            DeclareLaunchArgument("arm_token", default_value=""),
            DeclareLaunchArgument("drive_confirm", default_value=""),
            DeclareLaunchArgument("enable_round_trip_mission", default_value="False"),
            DeclareLaunchArgument("mission_confirm", default_value=""),
            DeclareLaunchArgument("enable_exploration_mission", default_value="False"),
            DeclareLaunchArgument("exploration_confirm", default_value=""),
            DeclareLaunchArgument("use_rviz", default_value="False"),
            DeclareLaunchArgument("enable_run_recorder", default_value="False"),
            DeclareLaunchArgument("recorder_output_dir", default_value="data/runs/ros_blackbox"),
            DeclareLaunchArgument("oak_enable_color", default_value="False"),
            DeclareLaunchArgument("oak_enable_pointcloud", default_value="False"),
            DeclareLaunchArgument("recorder_record_images", default_value="False"),
            DeclareLaunchArgument("drive_startup_delay_s", default_value="6.0"),
            DeclareLaunchArgument("oak_startup_delay_s", default_value="8.0"),
            DeclareLaunchArgument("vslam_startup_delay_s", default_value="6.0"),
            DeclareLaunchArgument("vslam_enable_imu_fusion", default_value="True"),
            DeclareLaunchArgument("vslam_enable_image_denoising", default_value="False"),
            DeclareLaunchArgument("enable_mapping_sweep", default_value="False"),
            DeclareLaunchArgument("mapping_sweep_confirm", default_value=""),
            DeclareLaunchArgument("mapping_sweep_leg_distance_m", default_value="0.5"),
            DeclareLaunchArgument("enable_coverage_sweep", default_value="False"),
            DeclareLaunchArgument("coverage_sweep_confirm", default_value=""),
            DeclareLaunchArgument("coverage_sweep_output_dir", default_value="data/runs/ros_coverage_sweep"),
            DeclareLaunchArgument("coverage_sweep_max_duration_s", default_value="300.0"),
            DeclareLaunchArgument("coverage_sweep_max_total_distance_m", default_value="18.0"),
            DeclareLaunchArgument("coverage_sweep_startup_delay_s", default_value="2.0"),
            DeclareLaunchArgument("enable_learned_freespace_scan", default_value="False"),
            DeclareLaunchArgument("learned_freespace_grid_topic", default_value="/freespace_segmentation/occupancy_grid"),
            DeclareLaunchArgument("enable_ess_depth", default_value="False"),
            DeclareLaunchArgument(
                "ess_engine_file_path",
                default_value=PathJoinSubstitution(
                    [
                        EnvironmentVariable("ISAAC_ROS_WS", default_value="/home/sn15/code/sn15-chinna"),
                        "isaac_ros_assets",
                        "models",
                        "dnn_stereo_disparity",
                        "dnn_stereo_disparity_v4.1.0_onnx",
                        "light_ess.engine",
                    ]
                ),
            ),
            DeclareLaunchArgument("ess_threshold", default_value="0.4"),
            DeclareLaunchArgument("ess_input_layer_width", default_value="480"),
            DeclareLaunchArgument("ess_input_layer_height", default_value="288"),
            DeclareLaunchArgument("depth_obstacle_depth_topic", default_value="/oak/stereo/image_raw"),
            DeclareLaunchArgument("depth_obstacle_camera_info_topic", default_value="/oak/stereo/camera_info"),
            DeclareLaunchArgument("enable_collision_monitor", default_value="True"),
            DeclareLaunchArgument("navigation_perception_topic", default_value="/oak/rgbd/scan"),
            DeclareLaunchArgument("navigation_perception_type", default_value="scan"),
            DeclareLaunchArgument("require_cuda", default_value="True"),
            OpaqueFunction(function=_cuda_preflight),
            safety_gate,
            drive_bridge,
            TimerAction(
                period=drive_startup_delay_s,
                actions=[
                    LogInfo(msg="SN15 drive and safety startup window complete; starting OAK-D driver"),
                    depthai_driver,
                    TimerAction(
                        period=oak_startup_delay_s,
                        actions=[
                            LogInfo(msg="SN15 OAK-D startup window complete; starting Isaac ROS VSLAM and VSLAM gate"),
                            visual_slam,
                            vslam_gate,
                            TimerAction(
                                period=vslam_startup_delay_s,
                                actions=[
                                    LogInfo(
                                        msg=(
                                            "SN15 VSLAM startup window complete; safety gate is already running; "
                                            "starting OAK hardware depth, optional GPU stereo diagnostics, "
                                            "Nav2, mission, recorder, and RViz"
                                        )
                                    ),
                                    left_ess_camera_info_sanitizer,
                                    right_ess_camera_info_sanitizer,
                                    ess_stereo_timestamp_sync,
                                    ess_depth,
                                    disparity_baseline_patch,
                                    depth_scan_projector,
                                    coverage_velocity_smoother,
                                    coverage_velocity_smoother_lifecycle,
                                    collision_monitor,
                                    collision_monitor_lifecycle,
                                    nav2,
                                    navigation_supervisor,
                                    learned_freespace_scan,
                                    round_trip_mission,
                                    exploration_mission,
                                    run_recorder,
                                    mapping_sweep,
                                    TimerAction(
                                        period=coverage_sweep_startup_delay_s,
                                        actions=[
                                            LogInfo(msg="SN15 collision monitor startup window complete; starting coverage sweep"),
                                            coverage_sweep,
                                        ],
                                    ),
                                    rviz,
                                ],
                            ),
                        ],
                    ),
                ],
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=drive_bridge,
                    on_exit=[
                        OpaqueFunction(function=shutdown_once, kwargs={"reason": "sn15_drive_bridge exited"}),
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=visual_slam,
                    on_exit=[
                        OpaqueFunction(function=shutdown_once, kwargs={"reason": "visual_slam_launch_container exited"}),
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=coverage_sweep,
                    on_exit=[
                        OpaqueFunction(function=shutdown_once, kwargs={"reason": "sn15_coverage_sweep exited"}),
                    ],
                )
            ),
        ]
    )
