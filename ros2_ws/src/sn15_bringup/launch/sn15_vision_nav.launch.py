from __future__ import annotations

import os
from pathlib import Path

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
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

from sn15_bringup.gpu_preflight_core import validate_cuda_preflight


def _default_repo_root() -> str:
    configured = os.environ.get("SN15_REPO_ROOT")
    if configured:
        return configured
    launch_path = Path(__file__).resolve()
    for parent in launch_path.parents:
        if (parent / "pyproject.toml").is_file() and (parent / "ros2_ws").is_dir():
            return str(parent)
    return "/home/sn15/code/chinna/sn15-chinna"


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


def _static_base_tf(name: str, x: str, y: str, z: str, yaw: str, child: str, *, condition: IfCondition | None = None) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        condition=condition,
        arguments=[
            "--x",
            x,
            "--y",
            y,
            "--z",
            z,
            "--yaw",
            yaw,
            "--frame-id",
            "base_link",
            "--child-frame-id",
            child,
        ],
    )


def generate_launch_description() -> LaunchDescription:
    shutdown_once = _shutdown_once_factory()
    repo_root = _default_repo_root()
    fastdds_no_shm_profile = PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "fastdds_no_shm.xml"])
    oakd_params = LaunchConfiguration("oakd_params")
    isaac_vslam_params = LaunchConfiguration("isaac_vslam_params")
    nav2_params = LaunchConfiguration("nav2_params")
    use_nav2 = LaunchConfiguration("use_nav2")
    real_drive = LaunchConfiguration("real_drive")
    enable_oak_usb_monitor = LaunchConfiguration("enable_oak_usb_monitor")
    arm_token = LaunchConfiguration("arm_token")
    drive_confirm = LaunchConfiguration("drive_confirm")
    enable_wheel_feedback = LaunchConfiguration("enable_wheel_feedback")
    wheel_feedback_counts_per_revolution = LaunchConfiguration("wheel_feedback_counts_per_revolution")
    wheel_base_m = LaunchConfiguration("wheel_base_m")
    wheel_radius_m = LaunchConfiguration("wheel_radius_m")
    vslam_gate_publish_tf = LaunchConfiguration("vslam_gate_publish_tf")
    vslam_gate_max_publish_rate_hz = LaunchConfiguration("vslam_gate_max_publish_rate_hz")
    enable_fused_odom = LaunchConfiguration("enable_fused_odom")
    enable_round_trip_mission = LaunchConfiguration("enable_round_trip_mission")
    mission_confirm = LaunchConfiguration("mission_confirm")
    enable_exploration_mission = LaunchConfiguration("enable_exploration_mission")
    exploration_confirm = LaunchConfiguration("exploration_confirm")
    enable_patrol_mission = LaunchConfiguration("enable_patrol_mission")
    patrol_confirm = LaunchConfiguration("patrol_confirm")
    patrol_points_path = LaunchConfiguration("patrol_points_path")
    patrol_auto_start = LaunchConfiguration("patrol_auto_start")
    patrol_startup_delay_s = LaunchConfiguration("patrol_startup_delay_s")
    patrol_wait_at_waypoint_s = LaunchConfiguration("patrol_wait_at_waypoint_s")
    patrol_named_destination_wait_s = LaunchConfiguration("patrol_named_destination_wait_s")
    patrol_goal_timeout_s = LaunchConfiguration("patrol_goal_timeout_s")
    patrol_retry_failed_goals = LaunchConfiguration("patrol_retry_failed_goals")
    patrol_failed_goal_retry_delay_s = LaunchConfiguration("patrol_failed_goal_retry_delay_s")
    patrol_loop = LaunchConfiguration("patrol_loop")
    patrol_behavior_tree = LaunchConfiguration("patrol_behavior_tree")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    enable_run_recorder = LaunchConfiguration("enable_run_recorder")
    recorder_output_dir = LaunchConfiguration("recorder_output_dir")
    oak_enable_color = LaunchConfiguration("oak_enable_color")
    oak_enable_depth = LaunchConfiguration("oak_enable_depth")
    oak_enable_pointcloud = LaunchConfiguration("oak_enable_pointcloud")
    recorder_record_images = LaunchConfiguration("recorder_record_images")
    drive_startup_delay_s = LaunchConfiguration("drive_startup_delay_s")
    oak_startup_delay_s = LaunchConfiguration("oak_startup_delay_s")
    vslam_startup_delay_s = LaunchConfiguration("vslam_startup_delay_s")
    vslam_tracking_mode = LaunchConfiguration("vslam_tracking_mode")
    vslam_enable_image_denoising = LaunchConfiguration("vslam_enable_image_denoising")
    enable_visual_slam = LaunchConfiguration("enable_visual_slam")
    vslam_imu_topic = LaunchConfiguration("vslam_imu_topic")
    vslam_imu_frame = LaunchConfiguration("vslam_imu_frame")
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
    localization_scan_topic = LaunchConfiguration("localization_scan_topic")
    navigation_perception_topic = LaunchConfiguration("navigation_perception_topic")
    navigation_perception_type = LaunchConfiguration("navigation_perception_type")
    enable_navigation_supervisor = LaunchConfiguration("enable_navigation_supervisor")
    enable_obstacle_stop_logger = LaunchConfiguration("enable_obstacle_stop_logger")
    obstacle_stop_log_path = LaunchConfiguration("obstacle_stop_log_path")
    enable_amcl_jump_guard = LaunchConfiguration("enable_amcl_jump_guard")
    enable_static_map_server = LaunchConfiguration("enable_static_map_server")
    enable_amcl_localization = LaunchConfiguration("enable_amcl_localization")
    static_map_yaml = LaunchConfiguration("static_map_yaml")
    enable_map_odom_anchor = LaunchConfiguration("enable_map_odom_anchor")
    map_odom_anchor_odometry_topic = LaunchConfiguration("map_odom_anchor_odometry_topic")
    map_odom_anchor_require_vslam_health = LaunchConfiguration("map_odom_anchor_require_vslam_health")
    map_odom_anchor_path = LaunchConfiguration("map_odom_anchor_path")
    startup_pose_source = LaunchConfiguration("startup_pose_source")
    assume_start_at_saved_home = LaunchConfiguration("assume_start_at_saved_home")
    enable_robot_footprint_marker = LaunchConfiguration("enable_robot_footprint_marker")
    enable_rviz_teleop = LaunchConfiguration("enable_rviz_teleop")
    enable_home_navigator = LaunchConfiguration("enable_home_navigator")
    saved_home_path = LaunchConfiguration("saved_home_path")
    current_pose_path = LaunchConfiguration("current_pose_path")
    traversed_path_path = LaunchConfiguration("traversed_path_path")
    manual_teleop_cmd_vel_topic = LaunchConfiguration("manual_teleop_cmd_vel_topic")
    manual_teleop_linear_speed_mps = LaunchConfiguration("manual_teleop_linear_speed_mps")
    manual_teleop_angular_speed_radps = LaunchConfiguration("manual_teleop_angular_speed_radps")
    manual_teleop_command_timeout_s = LaunchConfiguration("manual_teleop_command_timeout_s")
    manual_teleop_latch_commands = LaunchConfiguration("manual_teleop_latch_commands")
    enable_blocked_forward_recovery = LaunchConfiguration("enable_blocked_forward_recovery")
    recovery_cmd_vel_topic = LaunchConfiguration("recovery_cmd_vel_topic")
    selected_cmd_vel_topic = LaunchConfiguration("selected_cmd_vel_topic")
    safety_gate_cmd_vel_in_topic = LaunchConfiguration("safety_gate_cmd_vel_in_topic")
    safety_enforce_vslam_health = LaunchConfiguration("safety_enforce_vslam_health")
    safety_require_map_pose_alignment = LaunchConfiguration("safety_require_map_pose_alignment")
    wheel_odom_frame = LaunchConfiguration("wheel_odom_frame")
    publish_wheel_odom_tf = LaunchConfiguration("publish_wheel_odom_tf")
    enable_ultrasonic_safety = LaunchConfiguration("enable_ultrasonic_safety")
    enable_ultrasonic_serial_bridge = LaunchConfiguration("enable_ultrasonic_serial_bridge")
    enable_ultrasonic_obstacle_scan = LaunchConfiguration("enable_ultrasonic_obstacle_scan")
    enable_external_imu = LaunchConfiguration("enable_external_imu")
    external_imu_port = LaunchConfiguration("external_imu_port")
    external_imu_baudrate = LaunchConfiguration("external_imu_baudrate")
    external_imu_frame = LaunchConfiguration("external_imu_frame")
    external_imu_x = LaunchConfiguration("external_imu_x")
    external_imu_y = LaunchConfiguration("external_imu_y")
    external_imu_z = LaunchConfiguration("external_imu_z")
    external_imu_yaw = LaunchConfiguration("external_imu_yaw")
    enable_rplidar = LaunchConfiguration("enable_rplidar")
    rplidar_scan_mode = LaunchConfiguration("rplidar_scan_mode")
    ultrasonic_serial_port = LaunchConfiguration("ultrasonic_serial_port")
    rear_ultrasonic_serial_port = LaunchConfiguration("rear_ultrasonic_serial_port")
    enable_nvblox_perception = LaunchConfiguration("enable_nvblox_perception")
    nvblox_params = LaunchConfiguration("nvblox_params")
    enable_ess_depth = LaunchConfiguration("enable_ess_depth")
    enable_depth_obstacle_scan = LaunchConfiguration("enable_depth_obstacle_scan")
    ess_engine_file_path = LaunchConfiguration("ess_engine_file_path")
    ess_threshold = LaunchConfiguration("ess_threshold")
    ess_input_layer_width = LaunchConfiguration("ess_input_layer_width")
    ess_input_layer_height = LaunchConfiguration("ess_input_layer_height")
    depth_obstacle_depth_topic = LaunchConfiguration("depth_obstacle_depth_topic")
    depth_obstacle_camera_info_topic = LaunchConfiguration("depth_obstacle_camera_info_topic")
    navigation_depth_range_m = LaunchConfiguration("navigation_depth_range_m")
    nav2_activation_delay_s = LaunchConfiguration("nav2_activation_delay_s")
    nvblox_activation_delay_s = LaunchConfiguration("nvblox_activation_delay_s")
    safety_max_reverse_linear_mps = LaunchConfiguration("safety_max_reverse_linear_mps")

    depthai_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("depthai_ros_driver_v3"), "launch", "driver.launch.py"])
        ),
        launch_arguments={
            "params_file": oakd_params,
            "name": "oak",
            "parent_frame": "base_link",
            "camera_model": "OAK-D-PRO",
            "cam_pos_x": "0.18",
            "cam_pos_y": "0.0",
            "cam_pos_z": "0.67",
            "cam_roll": "0.0",
            "cam_pitch": "0.0",
            "cam_yaw": "0.0",
            "publish_tf_from_calibration": "true",
            "imu_from_descr": "true",
            "pointcloud.enable": oak_enable_pointcloud,
            "enable_color": oak_enable_color,
            "enable_depth": oak_enable_depth,
            "enable_infra1": "true",
            "enable_infra2": "true",
            "use_rviz": "false",
            "depth_module.depth_profile": "640,400,30",
            "depth_module.infra_profile": "640,400,30",
            "rgb_camera.color_profile": "320,200,5",
        }.items(),
    )

    visual_slam = ComposableNodeContainer(
        name="visual_slam_launch_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_visual_slam, "'.lower() in ['true', '1', 'yes']"])),
        composable_node_descriptions=[],
    )

    vslam_left_converter = LoadComposableNodes(
        target_container=visual_slam,
        condition=IfCondition(PythonExpression(["'", enable_visual_slam, "'.lower() in ['true', '1', 'yes']"])),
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
        ],
    )

    vslam_right_converter = LoadComposableNodes(
        target_container=visual_slam,
        condition=IfCondition(PythonExpression(["'", enable_visual_slam, "'.lower() in ['true', '1', 'yes']"])),
        composable_node_descriptions=[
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
        ],
    )

    vslam_node = LoadComposableNodes(
        target_container=visual_slam,
        condition=IfCondition(PythonExpression(["'", enable_visual_slam, "'.lower() in ['true', '1', 'yes']"])),
        composable_node_descriptions=[
            ComposableNode(
                name="visual_slam_node",
                package="isaac_ros_visual_slam",
                plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
                parameters=[
                    isaac_vslam_params,
                    {
                        "tracking_mode": vslam_tracking_mode,
                        "enable_image_denoising": vslam_enable_image_denoising,
                        "imu_frame": vslam_imu_frame,
                    },
                ],
                remappings=[
                    ("visual_slam/image_0", "/sn15_vslam/left/image_mono"),
                    ("visual_slam/camera_info_0", "/oak/left/camera_info"),
                    ("visual_slam/image_1", "/sn15_vslam/right/image_mono"),
                    ("visual_slam/camera_info_1", "/oak/right/camera_info"),
                    ("visual_slam/imu", vslam_imu_topic),
                ],
            )
        ],
    )

    vslam_gate = Node(
        package="sn15_bringup",
        executable="sn15_vslam_gate",
        name="sn15_vslam_gate",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_visual_slam, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "odom_frame": "odom",
                "base_frame": "base_link",
                "max_odom_age_s": 1.20,
                "require_success_status": True,
                "required_consecutive_valid": 5,
                "max_valid_linear_speed_mps": 0.75,
                "max_valid_angular_speed_radps": 1.5,
                "max_valid_position_jump_m": 0.35,
                "max_absolute_position_m": 100.0,
                "max_distance_from_start_m": 30.0,
                "allow_automatic_reseed": True,
                "health_period_s": 0.1,
                "tf_republish_period_s": 0.05,
                "max_tf_republish_age_s": 0.75,
                "max_publish_rate_hz": vslam_gate_max_publish_rate_hz,
                "republish_held_odometry": True,
                "publish_tf": PythonExpression(
                    [
                        "not ('",
                        enable_fused_odom,
                        "'.lower() in ['true', '1', 'yes']) and ('",
                        vslam_gate_publish_tf,
                        "'.lower() in ['true', '1', 'yes'])",
                    ]
                ),
                "motion_command_timeout_s": 0.50,
                "pure_rotation_linear_epsilon_mps": 0.02,
                "pure_rotation_angular_min_radps": 0.04,
                "pure_rotation_max_xy_drift_m": 0.08,
            }
        ],
        remappings=[
            ("raw_odometry", "/visual_slam/tracking/odometry"),
            ("status", "/visual_slam/status"),
            ("cmd_vel", "/sn15/safe_cmd_vel"),
            ("odometry", "/sn15_vslam_gate/odometry"),
            ("health", "/sn15_vslam_gate/health"),
        ],
    )

    fused_odom_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="sn15_ekf_odom",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_fused_odom, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "use_sim_time": False,
                "frequency": 20.0,
                "sensor_timeout": 0.35,
                "two_d_mode": True,
                "transform_time_offset": 0.0,
                "transform_timeout": 0.2,
                "print_diagnostics": True,
                "publish_tf": True,
                "publish_acceleration": False,
                "map_frame": "map",
                "odom_frame": "odom",
                "base_link_frame": "base_link",
                "world_frame": "odom",
                "odom0": "/wheel_odom",
                "odom0_config": [
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    True,
                    False,
                    False,
                    False,
                    False,
                    True,
                    False,
                    False,
                    False,
                ],
                "odom0_queue_size": 10,
                "odom0_differential": False,
                "odom0_relative": False,
                "odom0_twist_rejection_threshold": 1.5,
                "imu0": vslam_imu_topic,
                "imu0_config": [
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    False,
                    True,
                    False,
                    False,
                    False,
                ],
                "imu0_queue_size": 30,
                "imu0_differential": False,
                "imu0_relative": False,
                "imu0_angular_velocity_rejection_threshold": 1.0,
                "imu0_remove_gravitational_acceleration": True,
            }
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

    static_map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_static_map_server,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        parameters=[
            {
                "yaml_filename": static_map_yaml,
                "frame_id": "map",
            }
        ],
        remappings=[("map", "/sn15/static_map")],
    )

    static_map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_static_map",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_static_map_server,
                    "'.lower() in ['true', '1', 'yes'] and not ('",
                    enable_amcl_localization,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["map_server"],
            }
        ],
    )

    static_map_active_guard = Node(
        package="sn15_bringup",
        executable="sn15_lifecycle_active_guard",
        name="sn15_static_map_active_guard",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_static_map_server,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        parameters=[
            {
                "target_node": "/map_server",
                "retry_period_s": 1.0,
                "max_attempts": 30,
            }
        ],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_amcl_localization,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        parameters=[nav2_params, {"scan_topic": localization_scan_topic}],
        remappings=[
            ("scan", localization_scan_topic),
            ("map", "/sn15/static_map"),
        ],
    )

    localization_scan_selector = Node(
        package="sn15_bringup",
        executable="sn15_localization_scan_selector",
        name="sn15_localization_scan_selector",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_nav2, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "rplidar_stale_timeout_s": 0.75,
                "oak_stale_timeout_s": 0.75,
                "rplidar_recover_hold_s": 2.0,
                "oak_fallback_enabled": False,
                "rplidar_retry_enabled": False,
                "rplidar_retry_period_s": 2.0,
                "initialpose_on_rplidar_recovery": True,
                "initialpose_xy_covariance": 0.05,
                "initialpose_yaw_covariance": 0.10,
                "state_publish_period_s": 0.5,
                "restamp_selected_scan": False,
            }
        ],
        remappings=[
            ("rplidar_scan", "/sn15/rplidar/filtered_scan"),
            ("oak_scan", "/oak/rgbd/scan"),
            ("selected_scan", localization_scan_topic),
        ],
    )

    amcl_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_static_map_server,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_amcl_localization,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["amcl"],
            }
        ],
    )

    map_odom_anchor = Node(
        package="sn15_bringup",
        executable="sn15_map_odom_anchor",
        name="sn15_map_odom_anchor",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    enable_map_odom_anchor,
                    "'.lower() in ['true', '1', 'yes'] and not ('",
                    enable_amcl_localization,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
        parameters=[
            {
                "map_frame": "map",
                "odom_frame": "odom",
                "base_frame": "base_link",
                "initialpose_topic": "/initialpose",
                "odometry_topic": map_odom_anchor_odometry_topic,
                "vslam_health_topic": "/sn15_vslam_gate/health",
                "require_vslam_health": map_odom_anchor_require_vslam_health,
                "static_map_topic": "/sn15/static_map",
                "traversed_path_topic": "/sn15/traversed_path",
                "static_map_yaml_path": static_map_yaml,
                "persist_path": map_odom_anchor_path,
                "home_pose_path": saved_home_path,
                "current_pose_path": current_pose_path,
                "traversed_path_path": traversed_path_path,
                "persist_current_pose_period_s": 1.0,
                "traversed_path_min_translation_m": 0.02,
                "traversed_path_min_yaw_rad": 0.03,
                "traversed_path_max_poses": 2000,
                "max_map_pose_jump_without_initialpose_m": 0.35,
                "preserve_map_pose_across_odom_reseed": True,
                "load_persisted_transform": False,
                "initialize_from_persisted_map_base": assume_start_at_saved_home,
                "startup_pose_source": startup_pose_source,
                "saved_home_defines_odom_origin": True,
                "publish_identity_until_initialized": False,
                "reject_initialpose_in_nonfree_map_cell": True,
                "occupied_cell_threshold": 65,
            }
        ],
    )

    robot_footprint_marker = Node(
        package="sn15_bringup",
        executable="sn15_robot_footprint_marker",
        name="sn15_robot_footprint_marker",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_robot_footprint_marker, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "frame_id": "base_link",
                "topic": "/sn15/robot_footprint_marker",
                "length_m": 0.55,
                "width_m": 0.42,
                "center_x_m": 0.0,
                "center_y_m": 0.0,
                "publish_period_s": 0.10,
            }
        ],
    )

    manual_teleop_relay = Node(
        package="sn15_bringup",
        executable="sn15_manual_teleop_relay",
        name="sn15_manual_teleop",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_rviz_teleop, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "cmd_vel_topic": manual_teleop_cmd_vel_topic,
                "linear_speed_mps": manual_teleop_linear_speed_mps,
                "angular_speed_radps": manual_teleop_angular_speed_radps,
                "command_timeout_s": manual_teleop_command_timeout_s,
                "latch_commands": manual_teleop_latch_commands,
                "publish_period_s": 0.05,
            }
        ],
    )

    cmd_vel_mux = Node(
        package="sn15_bringup",
        executable="sn15_cmd_vel_mux",
        name="sn15_cmd_vel_mux",
        output="screen",
        parameters=[
            {
                "source_timeout_s": 0.70,
                "publish_period_s": 0.05,
                "min_active_linear_mps": 0.005,
                "min_active_angular_radps": 0.01,
                "extra_manual_cmd_vel_topic": "/cmd_vel",
            }
        ],
        remappings=[
            ("nav_cmd_vel", "/cmd_vel_smoothed"),
            ("manual_cmd_vel", manual_teleop_cmd_vel_topic),
            ("recovery_cmd_vel", recovery_cmd_vel_topic),
            ("cmd_vel_out", selected_cmd_vel_topic),
        ],
    )

    blocked_forward_recovery = Node(
        package="sn15_bringup",
        executable="sn15_blocked_forward_recovery",
        name="sn15_blocked_forward_recovery",
        output="screen",
        condition=IfCondition(enable_blocked_forward_recovery),
        parameters=[
            {
                "forward_trigger_mps": 0.015,
                "blocked_trigger_duration_s": 2.0,
                "backup_distance_m": 0.12,
                "backup_speed_mps": 0.055,
                "angular_speed_radps": 0.0,
                "command_duration_s": 0.0,
                "cooldown_s": 5.0,
                "clear_cancel_duration_s": 9.0,
                "source_timeout_s": 0.70,
                "publish_period_s": 0.05,
            }
        ],
        remappings=[
            ("nav_cmd_vel", "/cmd_vel_smoothed"),
            ("blocked_cmd_vel", "/sn15/collision_cmd_vel"),
            ("safety_state", "/sn15_safety_gate/state"),
            ("obstacle_scan", localization_scan_topic),
            ("cmd_vel_out", recovery_cmd_vel_topic),
        ],
    )

    home_navigator = Node(
        package="sn15_bringup",
        executable="sn15_home_navigator",
        name="sn15_home_navigator",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    enable_home_navigator,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        parameters=[
            {
                "home_path": saved_home_path,
                "action_server": "navigate_to_pose",
                "compute_path_action_server": "compute_path_to_pose",
                "cancel_service": "/navigate_to_pose/_action/cancel_goal",
                "current_pose_topic": "/sn15_map_odom_anchor/state",
                "cmd_vel_topic": "/cmd_vel_nav",
                "safe_cmd_vel_topic": "/sn15/safe_cmd_vel",
                "current_pose_timeout_s": 1.5,
                "local_pose_align_enabled": True,
                "local_pose_align_max_distance_m": 0.85,
                "nav2_home_progress_watchdog_enabled": True,
                "nav2_home_no_progress_timeout_s": 18.0,
                "nav2_home_min_progress_m": 0.05,
                "nav2_home_min_yaw_progress_rad": 0.12,
                "nav2_home_distance_growth_watchdog_enabled": False,
                "nav2_home_max_distance_growth_m": 1.25,
                "nav2_home_distance_growth_timeout_s": 10.0,
                "nav2_home_rotate_only_timeout_s": 24.0,
                "nav2_home_cmd_passthrough_timeout_s": 8.0,
                "path_staging_enabled": True,
                "path_staging_min_goal_distance_m": 1.20,
                "path_staging_target_distance_m": 0.70,
                "path_staging_min_distance_m": 0.35,
                "path_staging_max_distance_m": 1.00,
                "path_staging_min_remaining_distance_m": 0.60,
                "path_staging_planner_id": "GridBased",
                "path_staging_timeout_s": 3.0,
                "local_yaw_align_enabled": True,
                "local_yaw_align_xy_tolerance_m": 0.08,
                "local_yaw_align_yaw_tolerance_rad": 0.04,
                "local_yaw_align_max_duration_s": 12.0,
                "local_yaw_align_max_angular_radps": 0.25,
                "local_yaw_align_min_angular_radps": 0.04,
                "local_yaw_align_no_progress_timeout_s": 3.0,
                "local_yaw_align_min_progress_rad": 0.03,
                "local_yaw_align_max_map_drift_m": 0.75,
                "local_pose_align_min_duration_s": 25.0,
                "local_pose_align_max_duration_s": 90.0,
                "local_pose_align_duration_margin_s": 8.0,
                "local_pose_align_max_pose_jump_m": 0.35,
                "local_pose_align_xy_goal_tolerance_m": 0.08,
                "local_pose_align_heading_gate_rad": 0.35,
                "local_pose_align_rotate_only_heading_rad": 0.70,
                "local_pose_align_max_linear_mps": 0.08,
                "local_pose_align_min_linear_mps": 0.025,
                "stop_services": [
                    "/sn15_manual_teleop/stop",
                    "/sn15_exploration_mission/stop",
                    "/sn15_round_trip_mission/cancel",
                    "/sn15_patrol_mission/stop",
                ],
                "pre_navigation_services": [
                    "/sn15_drive_bridge/lock_wheels",
                    "/sn15_safety_gate/reset",
                ],
                "pre_navigation_settle_s": 0.40,
                "pre_navigation_service_timeout_s": 2.0,
                "pre_navigation_clear_costmaps": True,
                "pre_navigation_clear_costmap_services": [
                    "/local_costmap/clear_entirely_local_costmap",
                    "/global_costmap/clear_entirely_global_costmap",
                ],
            }
        ],
    )

    nvblox_perception = ComposableNodeContainer(
        name="sn15_nvblox_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes'] and '",
                    enable_nvblox_perception,
                    "'.lower() in ['true', '1', 'yes']",
                ]
            )
        ),
        composable_node_descriptions=[
            ComposableNode(
                name="nvblox_node",
                package="nvblox_ros",
                plugin="nvblox::NvbloxNode",
                parameters=[nvblox_params],
                remappings=[
                    ("camera_0/depth/image", "/oak/stereo/image_raw"),
                    ("camera_0/depth/camera_info", "/oak/stereo/camera_info"),
                    ("camera_0/color/image", "/oak/rgb/image_raw"),
                    ("camera_0/color/camera_info", "/oak/rgb/camera_info"),
                ],
            )
        ],
    )

    depth_scan_projector = Node(
        package="sn15_bringup",
        executable="sn15_depth_obstacle_scan",
        name="sn15_depth_scan_projector",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    enable_depth_obstacle_scan,
                    "'.lower() in ['true', '1', 'yes'] and (('",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']) or ('",
                    enable_mapping_sweep,
                    "'.lower() in ['true', '1', 'yes']) or ('",
                    enable_coverage_sweep,
                    "'.lower() in ['true', '1', 'yes']))",
                ]
            )
        ),
        parameters=[
            {
                "scan_time": 0.0333,
                "output_frame": "base_link",
                "camera_x_m": 0.175,
                "camera_y_m": 0.0,
                "camera_z_m": 0.67,
                "min_obstacle_height_m": 0.30,
                "max_obstacle_height_m": 1.10,
                "range_min_m": 0.10,
                "range_max_m": navigation_depth_range_m,
                "angle_min_rad": -0.86,
                "angle_max_rad": 0.86,
                "angle_increment_rad": 0.01,
                "row_stride": 3,
                "col_stride": 2,
                "row_min_ratio": 0.25,
                "row_max_ratio": 0.70,
                "min_points_per_bin": 10,
                "self_mask_front_m": 0.55,
                "self_mask_rear_m": 0.34,
                "self_mask_half_width_m": 0.32,
                "stamp_scans_with_current_time": True,
                "stale_depth_stop_timeout_s": 0.75,
                "watchdog_publish_period_s": 0.10,
                "state_publish_period_s": 0.25,
                "min_valid_depth_points": 700,
                "processing_backend": "auto",
                "gpu_utilization_fallback_threshold": 85.0,
                "gpu_check_period_s": 1.0,
            }
        ],
        remappings=[
            ("depth", depth_obstacle_depth_topic),
            ("depth_camera_info", depth_obstacle_camera_info_topic),
            ("scan", "/oak/rgbd/scan"),
        ],
    )

    oak_pointcloud_sanitizer = Node(
        package="sn15_bringup",
        executable="sn15_pointcloud_sanitizer",
        name="sn15_pointcloud_sanitizer",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "('",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']) and ('",
                    oak_enable_pointcloud,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
        parameters=[
            {
                "min_depth_m": 0.20,
                "max_depth_m": navigation_depth_range_m,
                "voxel_leaf_m": 0.05,
                "min_points_per_voxel": 2,
                "max_points": 12000,
                "log_period_s": 5.0,
            }
        ],
        remappings=[
            ("points_in", "/oak/rgbd/points"),
            ("points_out", "/oak/rgbd/points_nav"),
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
            ("cmd_vel_smoothed", "/cmd_vel_smoothed"),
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
                "max_angular_radps": 0.30,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.02,
                "watchdog_timeout_s": 0.75,
                "command_timeout_s": 0.25,
                "command_period_s": 0.10,
                "exit_on_fault": True,
                "wheel_base_m": wheel_base_m,
                "wheel_radius_m": wheel_radius_m,
                "max_wheel_rpm": 100,
                "min_nonzero_wheel_rpm": 4,
                "can_transport_backend": "python_can",
                "can_send_attempts": 3,
                "can_retry_delay_s": 0.005,
                "can_usb_timeout_ms": 1000,
                "can_startup_usb_timeout_ms": 1000,
                "can_batch_delay_s": 0.001,
                "can_open_settle_s": 0.05,
                "enable_wheel_feedback": enable_wheel_feedback,
                "wheel_feedback_counts_per_revolution": wheel_feedback_counts_per_revolution,
                "wheel_feedback_period_s": 0.10,
                "wheel_feedback_left_position_inverted": False,
                "wheel_feedback_right_position_inverted": True,
                "wheel_odom_frame": wheel_odom_frame,
                "wheel_odom_child_frame": "base_link",
                "publish_wheel_odom_tf": PythonExpression(
                    [
                        "not ('",
                        enable_fused_odom,
                        "'.lower() in ['true', '1', 'yes']) and ('",
                        publish_wheel_odom_tf,
                        "'.lower() in ['true', '1', 'yes'])",
                    ]
                ),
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
                "max_reverse_linear_mps": safety_max_reverse_linear_mps,
                "max_angular_radps": 0.30,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.02,
                "watchdog_timeout_s": 0.70,
                "enforce_vslam_health": safety_enforce_vslam_health,
                "vslam_health_timeout_s": 1.5,
                "require_map_pose_alignment": safety_require_map_pose_alignment,
                "map_pose_alignment_timeout_s": 1.5,
                "reject_unconfirmed_current_pose_startup": True,
                "directional_depth_safety_enabled": False,
                "directional_depth_forward_stop_distance_m": 0.30,
                "directional_depth_forward_half_angle_rad": 0.42,
                "directional_depth_forward_corridor_start_m": -0.05,
                "directional_depth_forward_corridor_stop_m": 0.30,
                "directional_depth_forward_corridor_half_width_m": 0.45,
                "directional_depth_rotation_swept_radius_m": 0.45,
                "directional_depth_min_blocked_points": 3,
                "directional_depth_block_turning_when_front_blocked": True,
                "directional_depth_trigger_consecutive_scans": 3,
                "directional_depth_release_consecutive_scans": 6,
                "ultrasonic_safety_enabled": enable_ultrasonic_safety,
                "ultrasonic_stop_distance_m": 0.30,
                "ultrasonic_front_stop_distance_m": 0.32,
                "ultrasonic_rear_stop_distance_m": 0.30,
                "ultrasonic_default_min_range_m": 0.03,
                "ultrasonic_default_max_range_m": 4.0,
                "ultrasonic_stale_timeout_s": 0.45,
                "ultrasonic_stale_blocks_forward": False,
                "ultrasonic_trigger_consecutive_readings": 2,
                "ultrasonic_release_consecutive_readings": 4,
                "ultrasonic_topic_prefix": "/sn15/ultrasonic",
                "ultrasonic_sensor_names": [
                    "front_left",
                    "front_center",
                    "front_right",
                    "left",
                    "back_left",
                    "middle_back",
                    "back_right",
                    "right",
                ],
            }
        ],
        remappings=[
            ("cmd_vel_in", safety_gate_cmd_vel_in_topic),
            ("cmd_vel_out", "/sn15/safe_cmd_vel"),
            ("obstacle_scan", "/scan"),
        ],
    )

    rplidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="sn15_rplidar_tf",
        condition=IfCondition(PythonExpression(["'", enable_rplidar, "'.lower() in ['true', '1', 'yes']"])),
        arguments=[
            "--x",
            "0.205",
            "--y",
            "0.0",
            "--z",
            "0.13",
            "--yaw",
            "3.19",
            "--frame-id",
            "base_link",
            "--child-frame-id",
            "laser",
        ],
    )

    rplidar = Node(
        package="rplidar_ros",
        executable="rplidar_composition",
        name="sn15_rplidar",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_rplidar, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "serial_port": "/dev/ttyrpl",
                "serial_baudrate": 256000,
                "frame_id": "laser",
                "inverted": False,
                "angle_compensate": False,
                "scan_mode": rplidar_scan_mode,
            }
        ],
    )

    rplidar_self_filter = Node(
        package="sn15_bringup",
        executable="sn15_scan_self_filter",
        name="sn15_rplidar_self_filter",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_rplidar, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "sensor_x_m": 0.205,
                "sensor_y_m": 0.0,
                "sensor_yaw_rad": 3.19,
                "mask_front_m": 0.25,
                "mask_rear_m": 0.12,
                "mask_half_width_m": 0.48,
                "state_publish_every_n": 20,
            }
        ],
        remappings=[
            ("scan_in", "/scan"),
            ("scan_out", "/sn15/rplidar/filtered_scan"),
        ],
    )

    front_ultrasonic_serial_bridge = Node(
        package="sn15_bringup",
        executable="sn15_ultrasonic_serial_bridge",
        name="sn15_front_ultrasonic_serial_bridge",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ultrasonic_serial_bridge, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "port": ultrasonic_serial_port,
                "baud": 115200,
                "min_range_m": 0.03,
                "max_range_m": 4.0,
                "field_of_view_rad": 0.52,
                "sensor_names": ["front_right", "front_center", "front_left"],
                "stuck_all_sensors_range_m": 0.50,
                "stuck_all_sensors_tolerance_m": 0.005,
                "stuck_all_sensors_required_count": 2,
            }
        ],
    )

    rear_ultrasonic_serial_bridge = Node(
        package="sn15_bringup",
        executable="sn15_ultrasonic_serial_bridge",
        name="sn15_rear_ultrasonic_serial_bridge",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ultrasonic_serial_bridge, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "port": rear_ultrasonic_serial_port,
                "baud": 115200,
                "min_range_m": 0.03,
                "max_range_m": 4.0,
                "field_of_view_rad": 0.52,
                "sensor_names": ["left", "back_left", "middle_back", "back_right", "right"],
            }
        ],
    )
    ultrasonic_obstacle_scan = Node(
        package="sn15_bringup",
        executable="sn15_ultrasonic_obstacle_scan",
        name="sn15_ultrasonic_obstacle_scan",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ultrasonic_obstacle_scan, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "output_frame": "base_link",
                "topic_prefix": "/sn15/ultrasonic",
                "sensor_names": [
                    "front_left",
                    "front_center",
                    "front_right",
                    "left",
                    "right",
                ],
                "range_max_m": 2.05,
                "front_mark_distance_m": 2.00,
                "side_mark_distance_m": 2.00,
                "clear_range_m": 2.05,
                "project_clear_readings": False,
                "mark_half_width_rad": 0.12,
                "publish_period_s": 0.10,
            }
        ],
        remappings=[("scan", "/sn15/ultrasonic_obstacle_scan")],
    )
    rear_ultrasonic_obstacle_scan = Node(
        package="sn15_bringup",
        executable="sn15_ultrasonic_obstacle_scan",
        name="sn15_rear_ultrasonic_obstacle_scan",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_ultrasonic_obstacle_scan, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "output_frame": "base_link",
                "topic_prefix": "/sn15/ultrasonic",
                "sensor_names": [
                    "back_left",
                    "middle_back",
                    "back_right",
                ],
                "range_max_m": 2.05,
                "rear_mark_distance_m": 0.20,
                "clear_range_m": 0.20,
                "project_clear_readings": False,
                "mark_half_width_rad": 0.12,
                "publish_period_s": 0.10,
            }
        ],
        remappings=[("scan", "/sn15/rear_ultrasonic_obstacle_scan")],
    )
    ultrasonic_tf_condition = IfCondition(PythonExpression(["'", enable_ultrasonic_serial_bridge, "'.lower() in ['true', '1', 'yes']"]))
    ultrasonic_static_tfs = [
        _static_base_tf("sn15_front_left_ultrasonic_tf", "0.175", "0.14", "0.13", "0.0", "sn15_ultrasonic_front_left", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_front_center_ultrasonic_tf", "0.175", "0.0", "0.20", "0.0", "sn15_ultrasonic_front_center", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_front_right_ultrasonic_tf", "0.175", "-0.14", "0.13", "0.0", "sn15_ultrasonic_front_right", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_left_ultrasonic_tf", "-0.04", "0.24", "0.18", "1.5708", "sn15_ultrasonic_left", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_back_left_ultrasonic_tf", "-0.25", "0.18", "0.18", "2.3562", "sn15_ultrasonic_back_left", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_middle_back_ultrasonic_tf", "-0.34", "0.0", "0.18", "3.1416", "sn15_ultrasonic_middle_back", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_back_right_ultrasonic_tf", "-0.25", "-0.18", "0.18", "-2.3562", "sn15_ultrasonic_back_right", condition=ultrasonic_tf_condition),
        _static_base_tf("sn15_right_ultrasonic_tf", "-0.04", "-0.24", "0.18", "-1.5708", "sn15_ultrasonic_right", condition=ultrasonic_tf_condition),
    ]

    external_imu_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="sn15_external_imu_tf",
        condition=IfCondition(PythonExpression(["'", enable_external_imu, "'.lower() in ['true', '1', 'yes']"])),
        arguments=[
            "--x",
            external_imu_x,
            "--y",
            external_imu_y,
            "--z",
            external_imu_z,
            "--yaw",
            external_imu_yaw,
            "--frame-id",
            "base_link",
            "--child-frame-id",
            external_imu_frame,
        ],
    )

    external_imu = Node(
        package="sn15_bringup",
        executable="sn15_external_imu",
        name="sn15_external_imu",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_external_imu, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "port": external_imu_port,
                "baudrate": external_imu_baudrate,
                "frame_id": external_imu_frame,
            }
        ],
        remappings=[
            ("data", "/sn15/external_imu/data"),
            ("state", "/sn15/external_imu/state"),
        ],
    )

    oak_usb_monitor = Node(
        package="sn15_bringup",
        executable="sn15_oak_usb_monitor",
        name="sn15_oak_usb_monitor",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_oak_usb_monitor, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "minimum_runtime_speed_mbps": 5000.0,
                "startup_grace_s": 12.0,
                "enforce_estop": real_drive,
                "estop_service": "/sn15_safety_gate/estop",
                "publish_period_s": 1.0,
            }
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
                "costmap_timeout_s": 2.5,
                "costmap_goal_sample_radius_m": 0.15,
                "min_forward_goal_distance_m": 0.20,
                "forward_goal_search_step_m": 0.05,
                "lethal_cost_threshold": 253,
                "allow_unknown_costmap_goal": False,
                "footprint_half_length_m": 0.275,
                "footprint_half_width_m": 0.210,
                "footprint_padding_m": 0.02,
                "corridor_check_step_m": 0.05,
                "require_local_costmap_goal_clear": True,
                "require_navigation_supervisor_ready": True,
                "navigation_supervisor_timeout_s": 1.0,
            }
        ],
    )

    patrol_mission = Node(
        package="sn15_patrol",
        executable="sn15_patrol_mission",
        name="sn15_patrol_mission",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "('",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']) and ('",
                    enable_patrol_mission,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
        parameters=[
            {
                "enabled": enable_patrol_mission,
                "patrol_confirm": patrol_confirm,
                "points_path": patrol_points_path,
                "frame_id": "map",
                "action_server": "navigate_to_pose",
                "behavior_tree": patrol_behavior_tree,
                "server_timeout_s": 10.0,
                "auto_start": patrol_auto_start,
                "auto_start_delay_s": patrol_startup_delay_s,
                "wait_at_waypoint_s": patrol_wait_at_waypoint_s,
                "named_destination_wait_s": patrol_named_destination_wait_s,
                "goal_timeout_s": patrol_goal_timeout_s,
                "retry_failed_goals": patrol_retry_failed_goals,
                "failed_goal_retry_delay_s": patrol_failed_goal_retry_delay_s,
                "loop": patrol_loop,
                "require_vslam_ready": True,
                "vslam_health_topic": "/sn15_vslam_gate/health",
                "vslam_health_timeout_s": 2.0,
                "require_navigation_supervisor_ready": True,
                "navigation_supervisor_topic": "/sn15_navigation_supervisor/state",
                "navigation_supervisor_timeout_s": 2.0,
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
                "planner_action_server": "compute_path_to_pose",
                "planner_id": "GridBased",
                "require_reachable_plan": True,
                "planner_validation_timeout_s": 4.0,
                "planner_validation_successes_required": 2,
                "planner_revalidation_delay_s": 0.35,
                "unreachable_candidate_retry_pause_s": 5.0,
                "min_valid_plan_poses": 2,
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
                "escape_min_goal_distance_m": 0.12,
                "frontier_min_cluster_cells": 3,
                "free_cost_threshold": 40,
                "max_traversable_cost": 180,
                "lethal_cost_threshold": 253,
                "forward_alignment_weight": 18.0,
                "reverse_alignment_penalty": 18.0,
                "heading_error_weight": 4.0,
                "max_candidate_goals": 24,
                "footprint_half_length_m": 0.275,
                "footprint_half_width_m": 0.210,
                "footprint_padding_m": 0.04,
            }
        ],
    )

    navigation_supervisor = Node(
        package="sn15_bringup",
        executable="sn15_navigation_supervisor",
        name="sn15_navigation_supervisor",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "('",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']) and ('",
                    enable_navigation_supervisor,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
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

    obstacle_stop_logger = Node(
        package="sn15_bringup",
        executable="sn15_obstacle_stop_logger",
        name="sn15_obstacle_stop_logger",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_obstacle_stop_logger, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "log_path": obstacle_stop_log_path,
                "rplidar_stop_distance_m": 0.26,
                "rplidar_x_m": 0.205,
                "rplidar_yaw_rad": 3.19,
                "rplidar_front_start_x_m": 0.20,
                "rplidar_front_half_width_m": 0.38,
                "ultrasonic_front_stop_distance_m": 0.32,
                "ultrasonic_rear_stop_distance_m": 0.30,
                "ultrasonic_sensor_names": [
                    "front_left",
                    "front_center",
                    "front_right",
                    "left",
                    "back_left",
                    "middle_back",
                    "back_right",
                    "right",
                ],
            }
        ],
    )

    amcl_jump_guard = Node(
        package="sn15_bringup",
        executable="sn15_amcl_jump_guard",
        name="sn15_amcl_jump_guard",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "('",
                    use_nav2,
                    "'.lower() in ['true', '1', 'yes']) and ('",
                    enable_amcl_localization,
                    "'.lower() in ['true', '1', 'yes']) and ('",
                    enable_amcl_jump_guard,
                    "'.lower() in ['true', '1', 'yes'])",
                ]
            )
        ),
        parameters=[
            {
                "max_map_jump_m": 0.55,
                "max_map_yaw_jump_rad": 0.55,
                "max_odom_motion_for_jump_m": 0.20,
                "max_odom_yaw_for_jump_rad": 0.25,
                "startup_grace_s": 5.0,
                "relocalization_grace_s": 3.0,
                "action_cooldown_s": 2.0,
                "cancel_service": "/navigate_to_pose/_action/cancel_goal",
                "stop_services": [
                    "/sn15_manual_teleop/stop",
                    "/sn15_drive_bridge/lock_wheels",
                ],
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
        arguments=["-d", rviz_config],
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
                "linear_mps": 0.08,
                "angular_radps": 0.18,
                "turn_angle_rad": 1.57079632679,
                "min_front_clearance_m": 0.80,
                "min_turn_clearance_m": 0.45,
                "min_front_obstacle_bins": 5,
                "min_turn_obstacle_bins": 5,
                "turn_until_front_clear": True,
                "min_clear_turn_angle_rad": 0.25,
                "max_depth_health_age_s": 0.75,
                "drive_ack_grace_s": 1.2,
                "safety_filter_grace_s": 5.0,
                "safety_startup_grace_s": 3.0,
                "executable_linear_deadband_mps": 0.015,
                "executable_angular_deadband_radps": 0.06,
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
                    EnvironmentVariable("SN15_CUDA_LIBRARY_PATH", default_value="/usr/local/cuda/targets/x86_64-linux/lib"),
                    ":",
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
            DeclareLaunchArgument("enable_oak_usb_monitor", default_value="True"),
            DeclareLaunchArgument("arm_token", default_value=""),
            DeclareLaunchArgument("drive_confirm", default_value=""),
            DeclareLaunchArgument("enable_wheel_feedback", default_value="False"),
            DeclareLaunchArgument("wheel_feedback_counts_per_revolution", default_value="4096.0"),
            DeclareLaunchArgument("enable_round_trip_mission", default_value="False"),
            DeclareLaunchArgument("mission_confirm", default_value=""),
            DeclareLaunchArgument("enable_exploration_mission", default_value="False"),
            DeclareLaunchArgument("exploration_confirm", default_value=""),
            DeclareLaunchArgument("enable_patrol_mission", default_value="False"),
            DeclareLaunchArgument("patrol_confirm", default_value=""),
            DeclareLaunchArgument(
                "patrol_points_path",
                default_value=PathJoinSubstitution(
                    [repo_root, "ros2_ws", "src", "sn15_patrol", "patrol_points", "default_patrol.txt"]
                ),
            ),
            DeclareLaunchArgument("patrol_auto_start", default_value="False"),
            DeclareLaunchArgument("patrol_startup_delay_s", default_value="3.0"),
            DeclareLaunchArgument("patrol_wait_at_waypoint_s", default_value="1.0"),
            DeclareLaunchArgument("patrol_named_destination_wait_s", default_value="30.0"),
            DeclareLaunchArgument("patrol_goal_timeout_s", default_value="0.0"),
            DeclareLaunchArgument("patrol_retry_failed_goals", default_value="True"),
            DeclareLaunchArgument("patrol_failed_goal_retry_delay_s", default_value="2.0"),
            DeclareLaunchArgument("patrol_loop", default_value="True"),
            DeclareLaunchArgument(
                "patrol_behavior_tree",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_patrol"), "behavior_trees", "sn15_patrol_replanning.xml"]),
            ),
            DeclareLaunchArgument("use_rviz", default_value="False"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_map_goal.rviz"]),
            ),
            DeclareLaunchArgument("enable_run_recorder", default_value="False"),
            DeclareLaunchArgument("recorder_output_dir", default_value="data/runs/ros_blackbox"),
            DeclareLaunchArgument("oak_enable_color", default_value="False"),
            DeclareLaunchArgument("oak_enable_depth", default_value="False"),
            DeclareLaunchArgument("oak_enable_pointcloud", default_value="False"),
            DeclareLaunchArgument("recorder_record_images", default_value="False"),
            DeclareLaunchArgument("drive_startup_delay_s", default_value="6.0"),
            DeclareLaunchArgument("oak_startup_delay_s", default_value="8.0"),
            DeclareLaunchArgument("vslam_startup_delay_s", default_value="24.0"),
            DeclareLaunchArgument("vslam_tracking_mode", default_value="1"),
            DeclareLaunchArgument("vslam_enable_image_denoising", default_value="False"),
            DeclareLaunchArgument("enable_visual_slam", default_value="True"),
            DeclareLaunchArgument("vslam_imu_topic", default_value="/oak/imu/data"),
            DeclareLaunchArgument("vslam_imu_frame", default_value="oak_imu_frame"),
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
            DeclareLaunchArgument("enable_depth_obstacle_scan", default_value="False"),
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
            DeclareLaunchArgument("navigation_depth_range_m", default_value="5.0"),
            DeclareLaunchArgument("nav2_activation_delay_s", default_value="4.0"),
            DeclareLaunchArgument("nvblox_activation_delay_s", default_value="1.0"),
            DeclareLaunchArgument("safety_max_reverse_linear_mps", default_value="0.055"),
            DeclareLaunchArgument("localization_scan_topic", default_value="/sn15/localization_scan"),
            DeclareLaunchArgument("navigation_perception_topic", default_value="/sn15/localization_scan"),
            DeclareLaunchArgument("navigation_perception_type", default_value="scan"),
            DeclareLaunchArgument("enable_navigation_supervisor", default_value="True"),
            DeclareLaunchArgument("enable_obstacle_stop_logger", default_value="True"),
            DeclareLaunchArgument("obstacle_stop_log_path", default_value="data/runs/obstacle_stop_test/latest.jsonl"),
            DeclareLaunchArgument("enable_amcl_jump_guard", default_value="True"),
            DeclareLaunchArgument("enable_static_map_server", default_value="True"),
            DeclareLaunchArgument("enable_amcl_localization", default_value="True"),
            DeclareLaunchArgument("enable_map_odom_anchor", default_value="False"),
            DeclareLaunchArgument("map_odom_anchor_odometry_topic", default_value="/sn15_vslam_gate/odometry"),
            DeclareLaunchArgument("map_odom_anchor_require_vslam_health", default_value="True"),
            DeclareLaunchArgument("assume_start_at_saved_home", default_value="True"),
            DeclareLaunchArgument("startup_pose_source", default_value="saved_home"),
            DeclareLaunchArgument("enable_robot_footprint_marker", default_value="True"),
            DeclareLaunchArgument(
                "map_odom_anchor_path",
                default_value=PathJoinSubstitution(
                    [
                        EnvironmentVariable("SN15_REPO_ROOT", default_value=repo_root),
                        "maps",
                        "map_56.map_odom_anchor.json",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "static_map_yaml",
                default_value=PathJoinSubstitution(
                    [
                        EnvironmentVariable("SN15_REPO_ROOT", default_value=repo_root),
                        "maps",
                        "map_56.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument("enable_rviz_teleop", default_value="False"),
            DeclareLaunchArgument("enable_home_navigator", default_value="False"),
            DeclareLaunchArgument(
                "saved_home_path",
                default_value=PathJoinSubstitution(
                    [
                        EnvironmentVariable("SN15_REPO_ROOT", default_value=repo_root),
                        "maps",
                        "map_56.home.json",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "current_pose_path",
                default_value=PathJoinSubstitution(
                    [
                        EnvironmentVariable("SN15_REPO_ROOT", default_value=repo_root),
                        "maps",
                        "map_56.current_pose.json",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "traversed_path_path",
                default_value=PathJoinSubstitution(
                    [
                        EnvironmentVariable("SN15_REPO_ROOT", default_value=repo_root),
                        "maps",
                        "map_56.traversed_path.jsonl",
                    ]
                ),
            ),
            DeclareLaunchArgument("manual_teleop_cmd_vel_topic", default_value="/sn15/manual_cmd_vel"),
            DeclareLaunchArgument("manual_teleop_linear_speed_mps", default_value="0.08"),
            DeclareLaunchArgument("manual_teleop_angular_speed_radps", default_value="0.16"),
            DeclareLaunchArgument("manual_teleop_command_timeout_s", default_value="0.80"),
            DeclareLaunchArgument("manual_teleop_latch_commands", default_value="True"),
            DeclareLaunchArgument("enable_blocked_forward_recovery", default_value="False"),
            DeclareLaunchArgument("recovery_cmd_vel_topic", default_value="/sn15/recovery_cmd_vel"),
            DeclareLaunchArgument("selected_cmd_vel_topic", default_value="/sn15/selected_cmd_vel"),
            DeclareLaunchArgument("safety_gate_cmd_vel_in_topic", default_value="/sn15/selected_cmd_vel"),
            DeclareLaunchArgument("safety_enforce_vslam_health", default_value="False"),
            DeclareLaunchArgument("safety_require_map_pose_alignment", default_value="False"),
            DeclareLaunchArgument("wheel_base_m", default_value="0.36"),
            DeclareLaunchArgument("wheel_radius_m", default_value="0.045"),
            DeclareLaunchArgument("enable_fused_odom", default_value="False"),
            DeclareLaunchArgument("vslam_gate_publish_tf", default_value="True"),
            DeclareLaunchArgument("vslam_gate_max_publish_rate_hz", default_value="20.0"),
            DeclareLaunchArgument("wheel_odom_frame", default_value="odom"),
            DeclareLaunchArgument("publish_wheel_odom_tf", default_value="False"),
            DeclareLaunchArgument("enable_ultrasonic_safety", default_value="True"),
            DeclareLaunchArgument("enable_ultrasonic_serial_bridge", default_value="True"),
            DeclareLaunchArgument("enable_ultrasonic_obstacle_scan", default_value="True"),
            DeclareLaunchArgument("enable_external_imu", default_value="False"),
            DeclareLaunchArgument("external_imu_port", default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"),
            DeclareLaunchArgument("external_imu_baudrate", default_value="115200"),
            DeclareLaunchArgument("external_imu_frame", default_value="external_imu_link"),
            DeclareLaunchArgument("external_imu_x", default_value="0.0"),
            DeclareLaunchArgument("external_imu_y", default_value="0.0"),
            DeclareLaunchArgument("external_imu_z", default_value="0.20"),
            DeclareLaunchArgument("external_imu_yaw", default_value="0.0"),
            DeclareLaunchArgument("enable_rplidar", default_value="True"),
            DeclareLaunchArgument("rplidar_scan_mode", default_value=""),
            DeclareLaunchArgument(
                "ultrasonic_serial_port",
                default_value="/dev/serial/by-id/usb-Waveshare_RP2040_Zero_E6635C469F6E1628-if00",
            ),
            DeclareLaunchArgument(
                "rear_ultrasonic_serial_port",
                default_value="/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0",
            ),
            DeclareLaunchArgument("enable_nvblox_perception", default_value="False"),
            DeclareLaunchArgument(
                "nvblox_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "sn15_nvblox.yaml"]),
            ),
            DeclareLaunchArgument("require_cuda", default_value="True"),
            OpaqueFunction(function=_cuda_preflight),
            rplidar_tf,
            rplidar,
            rplidar_self_filter,
            front_ultrasonic_serial_bridge,
            rear_ultrasonic_serial_bridge,
            ultrasonic_obstacle_scan,
            rear_ultrasonic_obstacle_scan,
            *ultrasonic_static_tfs,
            external_imu_tf,
            external_imu,
            cmd_vel_mux,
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
                            LogInfo(msg="SN15 OAK-D startup window complete; starting Isaac ROS VSLAM and VSLAM gate when enabled"),
                            visual_slam,
                            TimerAction(period=1.0, actions=[vslam_left_converter]),
                            TimerAction(period=7.0, actions=[vslam_right_converter]),
                            TimerAction(period=13.0, actions=[vslam_node]),
                            vslam_gate,
                            TimerAction(
                                period=vslam_startup_delay_s,
                                actions=[
                                    LogInfo(
                                        msg=(
                                            "SN15 odometry startup window complete; safety gate is already running; "
                                            "starting optional depth perception, Nav2, mission, recorder, and RViz"
                                        )
                                    ),
                                    left_ess_camera_info_sanitizer,
                                    right_ess_camera_info_sanitizer,
                                    ess_stereo_timestamp_sync,
                                    oak_usb_monitor,
                                    ess_depth,
                                    disparity_baseline_patch,
                                    depth_scan_projector,
                                    oak_pointcloud_sanitizer,
                                    fused_odom_ekf,
                                    coverage_velocity_smoother,
                                    coverage_velocity_smoother_lifecycle,
                                    static_map_server,
                                    static_map_lifecycle,
                                    static_map_active_guard,
                                    localization_scan_selector,
                                    amcl,
                                    amcl_lifecycle,
                                    map_odom_anchor,
                                    robot_footprint_marker,
                                    learned_freespace_scan,
                                    TimerAction(
                                        period=nvblox_activation_delay_s,
                                        actions=[
                                            LogInfo(
                                                msg=(
                                                    "SN15 static map and optional perception startup window complete; "
                                                    "starting optional nvblox perception before Nav2"
                                                )
                                            ),
                                            nvblox_perception,
                                            TimerAction(
                                                period=nav2_activation_delay_s,
                                                actions=[
                                                    LogInfo(msg="SN15 optional nvblox startup window complete; starting Nav2 lifecycle stack"),
                                                    nav2,
                                                    manual_teleop_relay,
                                                    blocked_forward_recovery,
                                                    home_navigator,
                                                    navigation_supervisor,
                                                    obstacle_stop_logger,
                                                    amcl_jump_guard,
                                                    round_trip_mission,
                                                    patrol_mission,
                                                    exploration_mission,
                                                    run_recorder,
                                                    mapping_sweep,
                                                    TimerAction(
                                                        period=coverage_sweep_startup_delay_s,
                                                        actions=[
                                                            LogInfo(msg="SN15 Nav2 startup window complete; starting optional coverage sweep if enabled"),
                                                            coverage_sweep,
                                                        ],
                                                    ),
                                                ],
                                            ),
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
