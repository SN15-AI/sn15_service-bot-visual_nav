from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    repo_root = EnvironmentVariable("SN15_REPO_ROOT", default_value="/home/sn15/code/chinna/sn15-chinna")
    real_drive = LaunchConfiguration("real_drive")
    arm_token = LaunchConfiguration("arm_token")
    drive_confirm = LaunchConfiguration("drive_confirm")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    nav2_params = LaunchConfiguration("nav2_params")
    reference_map_yaml = LaunchConfiguration("reference_map_yaml")
    reference_home_path = LaunchConfiguration("reference_home_path")
    oak_home_path = LaunchConfiguration("oak_home_path")
    map_save_prefix = LaunchConfiguration("map_save_prefix")
    plan_output_dir = LaunchConfiguration("plan_output_dir")
    nav2_start_delay_s = LaunchConfiguration("nav2_start_delay_s")
    mapper_start_delay_s = LaunchConfiguration("mapper_start_delay_s")
    mapper_enabled = LaunchConfiguration("mapper_enabled")
    mapper_auto_start = LaunchConfiguration("mapper_auto_start")
    mapper_confirm = LaunchConfiguration("mapper_confirm")
    enable_depth_mapping_scan = LaunchConfiguration("enable_depth_mapping_scan")
    mapping_range_m = LaunchConfiguration("mapping_range_m")
    depth_mapping_range_m = LaunchConfiguration("depth_mapping_range_m")
    laser_x = LaunchConfiguration("laser_x")
    laser_y = LaunchConfiguration("laser_y")
    laser_z = LaunchConfiguration("laser_z")
    laser_yaw = LaunchConfiguration("laser_yaw")
    vslam_gate_publish_tf = LaunchConfiguration("vslam_gate_publish_tf")
    enable_external_imu = LaunchConfiguration("enable_external_imu")
    external_imu_port = LaunchConfiguration("external_imu_port")
    external_imu_baudrate = LaunchConfiguration("external_imu_baudrate")
    external_imu_frame = LaunchConfiguration("external_imu_frame")
    external_imu_x = LaunchConfiguration("external_imu_x")
    external_imu_y = LaunchConfiguration("external_imu_y")
    external_imu_z = LaunchConfiguration("external_imu_z")
    external_imu_yaw = LaunchConfiguration("external_imu_yaw")
    vslam_imu_topic = LaunchConfiguration("vslam_imu_topic")
    vslam_imu_frame = LaunchConfiguration("vslam_imu_frame")
    vslam_tracking_mode = LaunchConfiguration("vslam_tracking_mode")
    wheel_base_m = LaunchConfiguration("wheel_base_m")
    wheel_radius_m = LaunchConfiguration("wheel_radius_m")
    wheel_feedback_counts_per_revolution = LaunchConfiguration("wheel_feedback_counts_per_revolution")

    oak_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("sn15_bringup"), "launch", "sn15_oak_mapping.launch.py"])
        ),
        launch_arguments={
            "use_rviz": "False",
            "oak_enable_color": "True",
            "oak_enable_pointcloud": "False",
            "rviz_config": rviz_config,
            "enable_depth_mapping_scan": enable_depth_mapping_scan,
            "mapping_range_m": mapping_range_m,
            "depth_mapping_range_m": depth_mapping_range_m,
            "laser_x": laser_x,
            "laser_y": laser_y,
            "laser_z": laser_z,
            "laser_yaw": laser_yaw,
            "vslam_gate_publish_tf": vslam_gate_publish_tf,
            "enable_external_imu": enable_external_imu,
            "external_imu_port": external_imu_port,
            "external_imu_baudrate": external_imu_baudrate,
            "external_imu_frame": external_imu_frame,
            "external_imu_x": external_imu_x,
            "external_imu_y": external_imu_y,
            "external_imu_z": external_imu_z,
            "external_imu_yaw": external_imu_yaw,
            "vslam_imu_topic": vslam_imu_topic,
            "vslam_imu_frame": vslam_imu_frame,
            "vslam_tracking_mode": vslam_tracking_mode,
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])
        ),
        launch_arguments={
            "params_file": nav2_params,
            "use_sim_time": "False",
            "autostart": "True",
            "use_composition": "False",
            "use_respawn": "False",
        }.items(),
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
            }
        ],
        remappings=[
            ("nav_cmd_vel", "/sn15/collision_cmd_vel"),
            ("manual_cmd_vel", "/sn15/manual_cmd_vel"),
            ("recovery_cmd_vel", "/sn15/recovery_cmd_vel"),
            ("cmd_vel_out", "/sn15/selected_cmd_vel"),
        ],
    )

    manual_teleop_relay = Node(
        package="sn15_bringup",
        executable="sn15_manual_teleop_relay",
        name="sn15_manual_teleop",
        output="screen",
        parameters=[
            {
                "cmd_vel_topic": "/sn15/manual_cmd_vel",
                "linear_speed_mps": 0.08,
                "angular_speed_radps": 0.16,
                "command_timeout_s": 0.80,
                "latch_commands": True,
            }
        ],
    )

    robot_footprint_marker = Node(
        package="sn15_bringup",
        executable="sn15_robot_footprint_marker",
        name="sn15_robot_footprint_marker",
        output="screen",
    )

    blocked_forward_recovery = Node(
        package="sn15_bringup",
        executable="sn15_blocked_forward_recovery",
        name="sn15_blocked_forward_recovery",
        output="screen",
        parameters=[
            {
                "forward_trigger_mps": 0.015,
                "angular_speed_radps": 0.10,
                "command_duration_s": 0.8,
                "cooldown_s": 0.2,
                "source_timeout_s": 0.70,
            }
        ],
        remappings=[
            ("nav_cmd_vel", "/sn15/collision_cmd_vel"),
            ("safety_state", "/sn15_safety_gate/state"),
            ("obstacle_scan", "/oak/rgbd/scan"),
            ("cmd_vel_out", "/sn15/recovery_cmd_vel"),
        ],
    )

    safety_gate = Node(
        package="sn15_bringup",
        executable="sn15_safety_gate",
        name="sn15_safety_gate",
        output="screen",
        parameters=[
            {
                "watchdog_timeout_s": 0.70,
                "zero_publish_period_s": 0.05,
                "state_publish_period_s": 0.5,
                "max_linear_mps": 0.045,
                "max_reverse_linear_mps": 0.025,
                "max_angular_radps": 0.11,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.02,
                "enforce_vslam_health": True,
                "vslam_health_timeout_s": 1.5,
                "require_map_pose_alignment": False,
                "directional_depth_safety_enabled": False,
                "directional_depth_forward_stop_distance_m": 0.75,
                "directional_depth_forward_half_angle_rad": 0.42,
                "directional_depth_forward_corridor_start_m": -0.05,
                "directional_depth_forward_corridor_stop_m": 0.75,
                "directional_depth_forward_corridor_half_width_m": 0.45,
                "directional_depth_rotation_swept_radius_m": 0.45,
                "directional_depth_min_blocked_points": 3,
                "directional_depth_block_turning_when_front_blocked": True,
                "directional_depth_trigger_consecutive_scans": 3,
                "directional_depth_release_consecutive_scans": 6,
                "ultrasonic_safety_enabled": False,
            }
        ],
        remappings=[
            ("cmd_vel_in", "/sn15/selected_cmd_vel"),
            ("cmd_vel_out", "/sn15/safe_cmd_vel"),
            ("obstacle_scan", "/oak/rgbd/scan"),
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
                "max_linear_mps": 0.045,
                "max_angular_radps": 0.11,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.02,
                "watchdog_timeout_s": 0.75,
                "command_timeout_s": 0.25,
                "command_period_s": 0.10,
                "exit_on_fault": True,
                "wheel_base_m": wheel_base_m,
                "wheel_radius_m": wheel_radius_m,
                "max_wheel_rpm": 55,
                "min_nonzero_wheel_rpm": 4,
                "can_transport_backend": "python_can",
                "can_send_attempts": 3,
                "can_retry_delay_s": 0.005,
                "can_open_settle_s": 0.05,
                "can_stop_channel_on_close": False,
                "enable_wheel_feedback": False,
                "wheel_feedback_counts_per_revolution": wheel_feedback_counts_per_revolution,
                "wheel_feedback_period_s": 0.05,
                "wheel_feedback_left_position_inverted": False,
                "wheel_feedback_right_position_inverted": True,
                "wheel_odom_frame": "odom",
                "wheel_odom_child_frame": "base_link",
                "publish_wheel_odom_tf": False,
            }
        ],
        remappings=[("cmd_vel", "/sn15/safe_cmd_vel")],
    )

    mapper = Node(
        package="sn15_bringup",
        executable="sn15_oak_reference_guided_mapper",
        name="sn15_oak_reference_guided_mapper",
        output="screen",
        parameters=[
            {
                "enabled": mapper_enabled,
                "auto_start": mapper_auto_start,
                "confirm": mapper_confirm,
                "reference_map_yaml": reference_map_yaml,
                "reference_home_path": reference_home_path,
                "oak_home_path": oak_home_path,
                "map_save_prefix": map_save_prefix,
                "plan_output_dir": plan_output_dir,
                "write_oak_home_from_first_odom": True,
                "overwrite_oak_home": True,
                "max_cycles": LaunchConfiguration("mapper_max_cycles"),
                "max_goal_failures": LaunchConfiguration("mapper_max_goal_failures"),
                "sample_spacing_m": LaunchConfiguration("sample_spacing_m"),
                "reference_clearance_m": LaunchConfiguration("reference_clearance_m"),
                "oak_goal_clearance_m": LaunchConfiguration("oak_goal_clearance_m"),
                "max_goal_distance_from_known_oak_free_m": LaunchConfiguration("max_goal_distance_from_known_oak_free_m"),
                "max_goals_per_cycle": 1,
                "yaw_offset_rad": LaunchConfiguration("yaw_offset_rad"),
                "scale": LaunchConfiguration("scale"),
            }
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

    return LaunchDescription(
        [
            DeclareLaunchArgument("real_drive", default_value="False"),
            DeclareLaunchArgument("arm_token", default_value=""),
            DeclareLaunchArgument("drive_confirm", default_value=""),
            DeclareLaunchArgument("use_rviz", default_value="True"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_operations_oak_mapping.rviz"]),
            ),
            DeclareLaunchArgument(
                "nav2_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "nav2_oak_slam_reference_explore.yaml"]),
            ),
            DeclareLaunchArgument(
                "reference_map_yaml",
                default_value=PathJoinSubstitution([repo_root, "maps", "sn15_fresh_nav_map.yaml"]),
            ),
            DeclareLaunchArgument(
                "reference_home_path",
                default_value=PathJoinSubstitution([repo_root, "maps", "sn15_fresh_nav_map.home.json"]),
            ),
            DeclareLaunchArgument(
                "oak_home_path",
                default_value=PathJoinSubstitution([repo_root, "maps", "sn15_fresh_nav_map.home.json"]),
            ),
            DeclareLaunchArgument(
                "map_save_prefix",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_fresh_reference_guided"]),
            ),
            DeclareLaunchArgument(
                "plan_output_dir",
                default_value=PathJoinSubstitution([repo_root, "data", "runs", "oak_reference_guided_mapper"]),
            ),
            DeclareLaunchArgument("nav2_start_delay_s", default_value="38.0"),
            DeclareLaunchArgument("mapper_start_delay_s", default_value="58.0"),
            DeclareLaunchArgument("mapper_enabled", default_value="False"),
            DeclareLaunchArgument("mapper_auto_start", default_value="False"),
            DeclareLaunchArgument("mapper_confirm", default_value=""),
            DeclareLaunchArgument("enable_depth_mapping_scan", default_value="True"),
            DeclareLaunchArgument("mapping_range_m", default_value="16.0"),
            DeclareLaunchArgument("depth_mapping_range_m", default_value="3.0"),
            DeclareLaunchArgument("laser_x", default_value="0.34"),
            DeclareLaunchArgument("laser_y", default_value="0.0"),
            DeclareLaunchArgument("laser_z", default_value="0.18"),
            DeclareLaunchArgument("laser_yaw", default_value="3.19"),
            DeclareLaunchArgument("vslam_gate_publish_tf", default_value="True"),
            DeclareLaunchArgument("enable_external_imu", default_value="True"),
            DeclareLaunchArgument("external_imu_port", default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"),
            DeclareLaunchArgument("external_imu_baudrate", default_value="115200"),
            DeclareLaunchArgument("external_imu_frame", default_value="external_imu_link"),
            DeclareLaunchArgument("external_imu_x", default_value="0.0"),
            DeclareLaunchArgument("external_imu_y", default_value="0.0"),
            DeclareLaunchArgument("external_imu_z", default_value="0.20"),
            DeclareLaunchArgument("external_imu_yaw", default_value="0.0"),
            DeclareLaunchArgument("vslam_imu_topic", default_value="/sn15/external_imu/data"),
            DeclareLaunchArgument("vslam_imu_frame", default_value="external_imu_link"),
            DeclareLaunchArgument("vslam_tracking_mode", default_value="1"),
            DeclareLaunchArgument("wheel_base_m", default_value="0.46"),
            DeclareLaunchArgument("wheel_radius_m", default_value="0.0508"),
            DeclareLaunchArgument("wheel_feedback_counts_per_revolution", default_value="4096.0"),
            DeclareLaunchArgument("mapper_max_cycles", default_value="12"),
            DeclareLaunchArgument("mapper_max_goal_failures", default_value="4"),
            DeclareLaunchArgument("sample_spacing_m", default_value="0.75"),
            DeclareLaunchArgument("reference_clearance_m", default_value="0.35"),
            DeclareLaunchArgument("oak_goal_clearance_m", default_value="0.25"),
            DeclareLaunchArgument("max_goal_distance_from_known_oak_free_m", default_value="0.85"),
            DeclareLaunchArgument("yaw_offset_rad", default_value="auto"),
            DeclareLaunchArgument("scale", default_value="1.0"),
            cmd_vel_mux,
            manual_teleop_relay,
            robot_footprint_marker,
            safety_gate,
            drive_bridge,
            oak_mapping,
            rviz,
        ]
    )
