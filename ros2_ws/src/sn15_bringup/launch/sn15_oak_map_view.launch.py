from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    repo_root = EnvironmentVariable("SN15_REPO_ROOT", default_value="/home/sn15/code/chinna/sn15-chinna")
    static_map_yaml = LaunchConfiguration("static_map_yaml")
    show_rviz = LaunchConfiguration("show_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    continue_posegraph = LaunchConfiguration("continue_posegraph")
    continue_pose_x = LaunchConfiguration("continue_pose_x")
    continue_pose_y = LaunchConfiguration("continue_pose_y")
    continue_pose_yaw = LaunchConfiguration("continue_pose_yaw")
    continue_posegraph_delay_s = LaunchConfiguration("continue_posegraph_delay_s")
    map_yaml_arg = DeclareLaunchArgument(
        "static_map_yaml",
        default_value=PathJoinSubstitution([repo_root, "maps", "oak_vision_autonomous_production_rviz_1.yaml"]),
    )
    show_rviz_arg = DeclareLaunchArgument("show_rviz", default_value="True")
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_live.rviz"]),
    )
    continue_posegraph_arg = DeclareLaunchArgument("continue_posegraph", default_value="")
    continue_pose_x_arg = DeclareLaunchArgument("continue_pose_x", default_value="0.0")
    continue_pose_y_arg = DeclareLaunchArgument("continue_pose_y", default_value="0.0")
    continue_pose_yaw_arg = DeclareLaunchArgument("continue_pose_yaw", default_value="0.0")
    continue_posegraph_delay_arg = DeclareLaunchArgument("continue_posegraph_delay_s", default_value="24.0")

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

    static_map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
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
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["map_server"],
            }
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(PythonExpression(["'", show_rviz, "'.lower() in ['true', '1', 'yes']"])),
        arguments=["-d", rviz_config],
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

    return LaunchDescription(
        [
            map_yaml_arg,
            show_rviz_arg,
            rviz_config_arg,
            continue_posegraph_arg,
            continue_pose_x_arg,
            continue_pose_y_arg,
            continue_pose_yaw_arg,
            continue_posegraph_delay_arg,
            oak_mapping,
            static_map_server,
            static_map_lifecycle,
            TimerAction(period=continue_posegraph_delay_s, actions=[deserialize_posegraph]),
            rviz,
        ]
    )
