from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    repo_root = EnvironmentVariable("SN15_REPO_ROOT", default_value="/home/sn15/code/chinna/sn15-chinna")
    reference_map_yaml = LaunchConfiguration("reference_map_yaml")
    oak_map_yaml = LaunchConfiguration("oak_map_yaml")
    reference_home_path = LaunchConfiguration("reference_home_path")
    oak_home_path = LaunchConfiguration("oak_home_path")
    output_path = LaunchConfiguration("output_path")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    use_map_server = LaunchConfiguration("use_map_server")
    auto_send_goals = LaunchConfiguration("auto_send_goals")
    auto_start = LaunchConfiguration("auto_start")
    confirm = LaunchConfiguration("confirm")

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="sn15_oak_reference_map_server",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_map_server, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "yaml_filename": oak_map_yaml,
                "frame_id": "map",
            }
        ],
        remappings=[
            ("map", "/sn15/static_map"),
            ("map_updates", "/sn15/static_map_updates"),
        ],
    )

    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="sn15_oak_reference_map_lifecycle",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_map_server, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["sn15_oak_reference_map_server"],
            }
        ],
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
                "sample_spacing_m": LaunchConfiguration("sample_spacing_m"),
                "reference_clearance_m": LaunchConfiguration("reference_clearance_m"),
                "oak_goal_clearance_m": LaunchConfiguration("oak_goal_clearance_m"),
                "max_goal_distance_from_known_oak_free_m": LaunchConfiguration("max_goal_distance_from_known_oak_free_m"),
                "max_goals": LaunchConfiguration("max_goals"),
                "yaw_offset_rad": LaunchConfiguration("yaw_offset_rad"),
                "scale": LaunchConfiguration("scale"),
                "auto_send_goals": auto_send_goals,
                "auto_start": auto_start,
                "confirm": confirm,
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
            DeclareLaunchArgument(
                "reference_map_yaml",
                default_value=PathJoinSubstitution([repo_root, "maps", "vijayawada_office_keepout_mask.yaml"]),
            ),
            DeclareLaunchArgument(
                "oak_map_yaml",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_restaurant_home_map_extended_3.yaml"]),
            ),
            DeclareLaunchArgument(
                "reference_home_path",
                default_value=PathJoinSubstitution([repo_root, "maps", "vijayawada_office_keepout_mask.home.json"]),
            ),
            DeclareLaunchArgument(
                "oak_home_path",
                default_value=PathJoinSubstitution([repo_root, "maps", "oak_restaurant_home_map_extended_3.home.json"]),
            ),
            DeclareLaunchArgument(
                "output_path",
                default_value=PathJoinSubstitution([repo_root, "data", "runs", "lidar_reference_explorer", "plan.json"]),
            ),
            DeclareLaunchArgument("sample_spacing_m", default_value="0.75"),
            DeclareLaunchArgument("reference_clearance_m", default_value="0.35"),
            DeclareLaunchArgument("oak_goal_clearance_m", default_value="0.25"),
            DeclareLaunchArgument("max_goal_distance_from_known_oak_free_m", default_value="0.85"),
            DeclareLaunchArgument("max_goals", default_value="40"),
            DeclareLaunchArgument("yaw_offset_rad", default_value="auto"),
            DeclareLaunchArgument("scale", default_value="1.0"),
            DeclareLaunchArgument("auto_send_goals", default_value="False"),
            DeclareLaunchArgument("auto_start", default_value="False"),
            DeclareLaunchArgument("confirm", default_value=""),
            DeclareLaunchArgument("use_map_server", default_value="True"),
            DeclareLaunchArgument("use_rviz", default_value="True"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_oak_reference_explorer.rviz"]),
            ),
            map_server,
            map_lifecycle,
            explorer,
            rviz,
        ]
    )
