from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, TimerAction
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
    nav2_params = LaunchConfiguration("nav2_params")
    rviz_config = LaunchConfiguration("rviz_config")
    reference_map_yaml = LaunchConfiguration("reference_map_yaml")
    oak_map_yaml = LaunchConfiguration("oak_map_yaml")
    reference_home_path = LaunchConfiguration("reference_home_path")
    oak_home_path = LaunchConfiguration("oak_home_path")
    output_path = LaunchConfiguration("output_path")
    continue_posegraph = LaunchConfiguration("continue_posegraph")
    continue_pose_x = LaunchConfiguration("continue_pose_x")
    continue_pose_y = LaunchConfiguration("continue_pose_y")
    continue_pose_yaw = LaunchConfiguration("continue_pose_yaw")
    continue_posegraph_delay_s = LaunchConfiguration("continue_posegraph_delay_s")
    nav2_start_delay_s = LaunchConfiguration("nav2_start_delay_s")
    explorer_start_delay_s = LaunchConfiguration("explorer_start_delay_s")
    explorer_auto_send_goals = LaunchConfiguration("explorer_auto_send_goals")
    explorer_auto_start = LaunchConfiguration("explorer_auto_start")
    explorer_confirm = LaunchConfiguration("explorer_confirm")
    max_goals = LaunchConfiguration("max_goals")

    oak_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("sn15_bringup"), "launch", "sn15_oak_mapping.launch.py"])
        ),
        launch_arguments={
            "use_rviz": "False",
            "oak_enable_color": "False",
            "oak_enable_pointcloud": "False",
        }.items(),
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
                "publish_period_s": 0.05,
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
                "max_linear_mps": 0.05,
                "max_reverse_linear_mps": 0.025,
                "max_angular_radps": 0.12,
                "linear_deadband_mps": 0.015,
                "angular_deadband_radps": 0.02,
                "enforce_vslam_health": True,
                "vslam_health_timeout_s": 1.5,
                "require_map_pose_alignment": False,
                "directional_depth_safety_enabled": True,
                "directional_depth_forward_stop_distance_m": 0.70,
                "directional_depth_forward_half_angle_rad": 0.42,
                "directional_depth_forward_corridor_start_m": -0.05,
                "directional_depth_forward_corridor_stop_m": 0.70,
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
                "max_linear_mps": 0.05,
                "max_angular_radps": 0.12,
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

    explorer = Node(
        package="sn15_bringup",
        executable="sn15_lidar_reference_explorer",
        name="sn15_lidar_reference_explorer",
        output="screen",
        parameters=[
            {
                "reference_map_yaml": reference_map_yaml,
                "oak_map_yaml": oak_map_yaml,
                "reference_home_path": reference_home_path,
                "oak_home_path": oak_home_path,
                "output_path": output_path,
                "frame_id": "map",
                "sample_spacing_m": 0.75,
                "reference_clearance_m": 0.35,
                "oak_goal_clearance_m": 0.25,
                "max_goal_distance_from_known_oak_free_m": 0.85,
                "max_goals": max_goals,
                "yaw_offset_rad": "auto",
                "scale": 1.0,
                "auto_send_goals": explorer_auto_send_goals,
                "auto_start": explorer_auto_start,
                "confirm": explorer_confirm,
                "server_timeout_s": 5.0,
                "goal_pause_s": 1.0,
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
                "nav2_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "nav2_oak_slam_reference_explore.yaml"]),
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_oak_mapping_live.rviz"]),
            ),
            DeclareLaunchArgument(
                "reference_map_yaml",
                default_value=PathJoinSubstitution([repo_root, "maps", "vijayawada_office_keepout_mask.yaml"]),
            ),
            DeclareLaunchArgument(
                "oak_map_yaml",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_restaurant_full_autonomous_continue_20260531_151856.yaml"]),
            ),
            DeclareLaunchArgument(
                "reference_home_path",
                default_value=PathJoinSubstitution([repo_root, "maps", "vijayawada_office_keepout_mask.home.json"]),
            ),
            DeclareLaunchArgument(
                "oak_home_path",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_restaurant_full_autonomous_continue_20260531_151856.home.json"]),
            ),
            DeclareLaunchArgument(
                "output_path",
                default_value=PathJoinSubstitution([repo_root, "data", "runs", "lidar_reference_explorer", "reference_guided_live_plan.json"]),
            ),
            DeclareLaunchArgument(
                "continue_posegraph",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_restaurant_full_autonomous_continue_20260531_151856"]),
            ),
            DeclareLaunchArgument("continue_pose_x", default_value="0.0378"),
            DeclareLaunchArgument("continue_pose_y", default_value="0.259"),
            DeclareLaunchArgument("continue_pose_yaw", default_value="-0.1199"),
            DeclareLaunchArgument("continue_posegraph_delay_s", default_value="28.0"),
            DeclareLaunchArgument("nav2_start_delay_s", default_value="38.0"),
            DeclareLaunchArgument("explorer_start_delay_s", default_value="54.0"),
            DeclareLaunchArgument("explorer_auto_send_goals", default_value="False"),
            DeclareLaunchArgument("explorer_auto_start", default_value="False"),
            DeclareLaunchArgument("explorer_confirm", default_value=""),
            DeclareLaunchArgument("max_goals", default_value="1"),
            cmd_vel_mux,
            safety_gate,
            drive_bridge,
            oak_mapping,
            TimerAction(period=continue_posegraph_delay_s, actions=[deserialize_posegraph]),
            TimerAction(period=nav2_start_delay_s, actions=[LogInfo(msg="SN15 starting Nav2 on live OAK SLAM map"), nav2, blocked_forward_recovery]),
            TimerAction(period=explorer_start_delay_s, actions=[LogInfo(msg="SN15 starting lidar-reference staged goal explorer"), explorer]),
            rviz,
        ]
    )
