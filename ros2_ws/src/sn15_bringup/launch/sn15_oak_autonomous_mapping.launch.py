from __future__ import annotations

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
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
    autonomous_start_delay_s = LaunchConfiguration("autonomous_start_delay_s")
    coverage_sweep_confirm = LaunchConfiguration("coverage_sweep_confirm")
    coverage_sweep_output_dir = LaunchConfiguration("coverage_sweep_output_dir")
    coverage_sweep_max_duration_s = LaunchConfiguration("coverage_sweep_max_duration_s")
    coverage_sweep_max_total_distance_m = LaunchConfiguration("coverage_sweep_max_total_distance_m")
    coverage_sweep_linear_mps = LaunchConfiguration("coverage_sweep_linear_mps")
    coverage_sweep_angular_radps = LaunchConfiguration("coverage_sweep_angular_radps")
    coverage_sweep_escape_reverse_distance_m = LaunchConfiguration("coverage_sweep_escape_reverse_distance_m")
    coverage_sweep_escape_reverse_timeout_s = LaunchConfiguration("coverage_sweep_escape_reverse_timeout_s")
    coverage_sweep_max_escape_recovery_cycles = LaunchConfiguration("coverage_sweep_max_escape_recovery_cycles")
    coverage_sweep_backtrack_distance_m = LaunchConfiguration("coverage_sweep_backtrack_distance_m")
    coverage_sweep_backtrack_timeout_s = LaunchConfiguration("coverage_sweep_backtrack_timeout_s")
    coverage_sweep_max_segments = LaunchConfiguration("coverage_sweep_max_segments")
    map_save_prefix = LaunchConfiguration("map_save_prefix")
    save_map_on_exit = LaunchConfiguration("save_map_on_exit")
    continue_posegraph = LaunchConfiguration("continue_posegraph")
    continue_pose_x = LaunchConfiguration("continue_pose_x")
    continue_pose_y = LaunchConfiguration("continue_pose_y")
    continue_pose_yaw = LaunchConfiguration("continue_pose_yaw")
    continue_posegraph_delay_s = LaunchConfiguration("continue_posegraph_delay_s")

    oak_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("sn15_bringup"), "launch", "sn15_oak_mapping.launch.py"])
        ),
        launch_arguments={
            "use_rviz": use_rviz,
            "oak_enable_color": "False",
            "oak_enable_pointcloud": "False",
        }.items(),
    )

    coverage_velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="sn15_coverage_velocity_smoother",
        output="screen",
        parameters=[
            {
                "use_sim_time": False,
                "smoothing_frequency": 20.0,
                "scale_velocities": False,
                "feedback": "OPEN_LOOP",
                "max_velocity": [0.06, 0.0, 0.14],
                "min_velocity": [-0.04, 0.0, -0.14],
                "max_accel": [0.04, 0.0, 0.22],
                "max_decel": [-0.08, 0.0, -0.30],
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
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["sn15_coverage_velocity_smoother"],
            }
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
                "max_linear_mps": 0.06,
                "max_reverse_linear_mps": 0.04,
                "max_angular_radps": 0.14,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.06,
                "enforce_vslam_health": True,
                "vslam_health_timeout_s": 1.5,
                "require_map_pose_alignment": False,
                "directional_depth_safety_enabled": True,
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
            ("cmd_vel_in", "/cmd_vel_smoothed"),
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
                "max_linear_mps": 0.06,
                "max_angular_radps": 0.14,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.02,
                "watchdog_timeout_s": 0.75,
                "command_timeout_s": 0.25,
                "command_period_s": 0.10,
                "exit_on_fault": True,
                "wheel_base_m": 0.46,
                "max_wheel_rpm": 60,
                "min_nonzero_wheel_rpm": 4,
                "can_transport_backend": "python_can",
                "can_send_attempts": 3,
                "can_retry_delay_s": 0.005,
                "can_open_settle_s": 0.05,
                "can_stop_channel_on_close": False,
            }
        ],
        remappings=[("cmd_vel", "/sn15/safe_cmd_vel")],
    )

    coverage_sweep = Node(
        package="sn15_bringup",
        executable="sn15_coverage_sweep",
        name="sn15_coverage_sweep",
        output="screen",
        parameters=[
            {
                "enabled": True,
                "confirm": coverage_sweep_confirm,
                "output_dir": coverage_sweep_output_dir,
                "cmd_vel_topic": "/sn15/coverage_cmd_vel",
                "segment_distance_m": 1.0,
                "turn_on_segment_distance": True,
                "linear_mps": coverage_sweep_linear_mps,
                "angular_radps": coverage_sweep_angular_radps,
                "turn_angle_rad": 1.57079632679,
                "min_front_clearance_m": 0.85,
                "min_turn_clearance_m": 0.50,
                "min_front_obstacle_bins": 5,
                "min_turn_obstacle_bins": 5,
                "turn_until_front_clear": True,
                "min_clear_turn_angle_rad": 0.25,
                "max_depth_health_age_s": 0.75,
                "drive_ack_grace_s": 1.2,
                "require_drive_ack": real_drive,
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
                "escape_reverse_distance_m": coverage_sweep_escape_reverse_distance_m,
                "escape_reverse_mps": 0.03,
                "escape_reverse_timeout_s": coverage_sweep_escape_reverse_timeout_s,
                "max_escape_recovery_cycles": coverage_sweep_max_escape_recovery_cycles,
                "breadcrumb_spacing_m": 0.25,
                "max_breadcrumbs": 80,
                "backtrack_distance_m": coverage_sweep_backtrack_distance_m,
                "backtrack_mps": 0.03,
                "backtrack_timeout_s": coverage_sweep_backtrack_timeout_s,
                "max_duration_s": coverage_sweep_max_duration_s,
                "max_total_distance_m": coverage_sweep_max_total_distance_m,
                "max_segments": coverage_sweep_max_segments,
                "shutdown_on_terminal_state": True,
            }
        ],
    )

    deserialize_posegraph = ExecuteProcess(
        cmd=[
            "ros2",
            "service",
            "call",
            "/slam_toolbox/deserialize_map",
            "slam_toolbox/srv/DeserializePoseGraph",
            [
                "{filename: '",
                continue_posegraph,
                "', match_type: 2, initial_pose: {x: ",
                continue_pose_x,
                ", y: ",
                continue_pose_y,
                ", theta: ",
                continue_pose_yaw,
                "}}",
            ],
        ],
        output="screen",
        condition=IfCondition(PythonExpression(["'", continue_posegraph, "' != ''"])),
    )

    save_map = ExecuteProcess(
        cmd=[
            "ros2",
            "service",
            "call",
            "/slam_toolbox/save_map",
            "slam_toolbox/srv/SaveMap",
            ["{name: {data: '", map_save_prefix, "'}}"],
        ],
        output="screen",
        condition=IfCondition(PythonExpression(["'", save_map_on_exit, "'.lower() in ['true', '1', 'yes']"])),
    )

    serialize_posegraph = ExecuteProcess(
        cmd=[
            "ros2",
            "service",
            "call",
            "/slam_toolbox/serialize_map",
            "slam_toolbox/srv/SerializePoseGraph",
            ["{filename: '", map_save_prefix, "'}"],
        ],
        output="screen",
        condition=IfCondition(PythonExpression(["'", save_map_on_exit, "'.lower() in ['true', '1', 'yes']"])),
    )

    shutdown_after_autonomous_mapping = EmitEvent(
        event=Shutdown(reason="OAK autonomous mapping sweep finished"),
    )

    shutdown_without_save = EmitEvent(
        event=Shutdown(reason="OAK autonomous mapping sweep finished without map save"),
        condition=UnlessCondition(PythonExpression(["'", save_map_on_exit, "'.lower() in ['true', '1', 'yes']"])),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("real_drive", default_value="False"),
            DeclareLaunchArgument("arm_token", default_value=""),
            DeclareLaunchArgument("drive_confirm", default_value=""),
            DeclareLaunchArgument("use_rviz", default_value="True"),
            DeclareLaunchArgument("autonomous_start_delay_s", default_value="26.0"),
            DeclareLaunchArgument("coverage_sweep_confirm", default_value=""),
            DeclareLaunchArgument(
                "coverage_sweep_output_dir",
                default_value=PathJoinSubstitution([repo_root, "data", "runs", "oak_autonomous_mapping"]),
            ),
            DeclareLaunchArgument("coverage_sweep_max_duration_s", default_value="180.0"),
            DeclareLaunchArgument("coverage_sweep_max_total_distance_m", default_value="8.0"),
            DeclareLaunchArgument("coverage_sweep_linear_mps", default_value="0.03"),
            DeclareLaunchArgument("coverage_sweep_angular_radps", default_value="0.10"),
            DeclareLaunchArgument("coverage_sweep_escape_reverse_distance_m", default_value="0.25"),
            DeclareLaunchArgument("coverage_sweep_escape_reverse_timeout_s", default_value="16.0"),
            DeclareLaunchArgument("coverage_sweep_max_escape_recovery_cycles", default_value="1"),
            DeclareLaunchArgument("coverage_sweep_backtrack_distance_m", default_value="0.50"),
            DeclareLaunchArgument("coverage_sweep_backtrack_timeout_s", default_value="24.0"),
            DeclareLaunchArgument("coverage_sweep_max_segments", default_value="24"),
            DeclareLaunchArgument(
                "map_save_prefix",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_vision_autonomous_v1"]),
            ),
            DeclareLaunchArgument("save_map_on_exit", default_value="True"),
            DeclareLaunchArgument("continue_posegraph", default_value=""),
            DeclareLaunchArgument("continue_pose_x", default_value="0.0"),
            DeclareLaunchArgument("continue_pose_y", default_value="0.0"),
            DeclareLaunchArgument("continue_pose_yaw", default_value="0.0"),
            DeclareLaunchArgument("continue_posegraph_delay_s", default_value="24.0"),
            oak_mapping,
            safety_gate,
            drive_bridge,
            TimerAction(period=continue_posegraph_delay_s, actions=[deserialize_posegraph]),
            TimerAction(
                period=autonomous_start_delay_s,
                actions=[
                    coverage_velocity_smoother,
                    coverage_velocity_smoother_lifecycle,
                    coverage_sweep,
                ],
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=coverage_sweep,
                    on_exit=[
                        save_map,
                        shutdown_without_save,
                    ],
                )
            ),
            RegisterEventHandler(OnProcessExit(target_action=save_map, on_exit=[serialize_posegraph])),
            RegisterEventHandler(OnProcessExit(target_action=serialize_posegraph, on_exit=[shutdown_after_autonomous_mapping])),
        ]
    )
