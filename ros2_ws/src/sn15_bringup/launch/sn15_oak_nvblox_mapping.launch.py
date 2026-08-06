from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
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


def generate_launch_description() -> LaunchDescription:
    oakd_params = LaunchConfiguration("oakd_params")
    isaac_vslam_params = LaunchConfiguration("isaac_vslam_params")
    nvblox_params = LaunchConfiguration("nvblox_params")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    oak_startup_delay_s = LaunchConfiguration("oak_startup_delay_s")
    vslam_startup_delay_s = LaunchConfiguration("vslam_startup_delay_s")
    oak_enable_color = LaunchConfiguration("oak_enable_color")
    oak_enable_pointcloud = LaunchConfiguration("oak_enable_pointcloud")
    vslam_tracking_mode = LaunchConfiguration("vslam_tracking_mode")
    vslam_enable_image_denoising = LaunchConfiguration("vslam_enable_image_denoising")
    enable_safety_scan = LaunchConfiguration("enable_safety_scan")
    depth_obstacle_depth_topic = LaunchConfiguration("depth_obstacle_depth_topic")
    depth_obstacle_camera_info_topic = LaunchConfiguration("depth_obstacle_camera_info_topic")

    fastdds_no_shm_profile = PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "fastdds_no_shm.xml"])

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
            "enable_depth": "true",
            "enable_infra1": "true",
            "enable_infra2": "true",
            "use_rviz": "false",
            "depth_module.depth_profile": "640,400,30",
            "depth_module.infra_profile": "640,400,30",
            "rgb_camera.color_profile": "640,400,15",
        }.items(),
    )

    visual_slam_and_nvblox = ComposableNodeContainer(
        name="sn15_oak_nvblox_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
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
                        "tracking_mode": vslam_tracking_mode,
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
            ),
            ComposableNode(
                name="nvblox_node",
                package="nvblox_ros",
                plugin="nvblox::NvbloxNode",
                parameters=[nvblox_params],
                remappings=[
                    ("camera_0/depth/image", "/oak/stereo/image_raw"),
                    ("camera_0/depth/camera_info", "/oak/stereo/camera_info"),
                    ("camera_0/color/image", "/oak/left/image_raw"),
                    ("camera_0/color/camera_info", "/oak/left/camera_info"),
                ],
            ),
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
                "max_odom_age_s": 1.20,
                "require_success_status": True,
                "required_consecutive_valid": 5,
                "max_valid_linear_speed_mps": 0.75,
                "max_valid_angular_speed_radps": 1.5,
                "max_valid_position_jump_m": 0.35,
                "max_distance_from_start_m": 30.0,
                "allow_automatic_reseed": True,
                "publish_tf": False,
                "health_period_s": 0.1,
                "tf_republish_period_s": 0.05,
                "max_tf_republish_age_s": 0.75,
                "republish_held_odometry": True,
            }
        ],
        remappings=[
            ("raw_odometry", "/visual_slam/tracking/odometry"),
            ("status", "/visual_slam/status"),
            ("odometry", "/sn15_vslam_gate/odometry"),
            ("health", "/sn15_vslam_gate/health"),
        ],
    )

    depth_scan_projector = Node(
        package="sn15_bringup",
        executable="sn15_depth_obstacle_scan",
        name="sn15_depth_scan_projector",
        output="screen",
        condition=IfCondition(PythonExpression(["'", enable_safety_scan, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "scan_time": 0.0333,
                "output_frame": "base_link",
                "camera_x_m": 0.175,
                "camera_y_m": 0.0,
                "camera_z_m": 0.67,
                "min_obstacle_height_m": 0.08,
                "max_obstacle_height_m": 1.20,
                "range_min_m": 0.12,
                "range_max_m": 2.5,
                "angle_min_rad": -0.95,
                "angle_max_rad": 0.95,
                "angle_increment_rad": 0.01,
                "row_stride": 3,
                "col_stride": 2,
                "min_points_per_bin": 2,
                "self_mask_front_m": 0.36,
                "self_mask_rear_m": 0.34,
                "self_mask_half_width_m": 0.24,
                "stamp_scans_with_current_time": True,
                "stale_depth_stop_timeout_s": 0.75,
                "watchdog_publish_period_s": 0.10,
                "state_publish_period_s": 0.25,
                "min_valid_depth_points": 512,
                "max_obstacle_points": 0,
                "max_finite_bins_for_spike": 0,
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
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "isaac_vslam_oak_mapping.yaml"]),
            ),
            DeclareLaunchArgument(
                "nvblox_params",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "config", "sn15_nvblox.yaml"]),
            ),
            DeclareLaunchArgument("use_rviz", default_value="True"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_oak_nvblox_mapping.rviz"]),
            ),
            DeclareLaunchArgument("oak_startup_delay_s", default_value="8.0"),
            DeclareLaunchArgument("vslam_startup_delay_s", default_value="5.0"),
            DeclareLaunchArgument("oak_enable_color", default_value="True"),
            DeclareLaunchArgument("oak_enable_pointcloud", default_value="False"),
            DeclareLaunchArgument("vslam_tracking_mode", default_value="1"),
            DeclareLaunchArgument("vslam_enable_image_denoising", default_value="False"),
            DeclareLaunchArgument("enable_safety_scan", default_value="True"),
            DeclareLaunchArgument("depth_obstacle_depth_topic", default_value="/oak/stereo/image_raw"),
            DeclareLaunchArgument("depth_obstacle_camera_info_topic", default_value="/oak/stereo/camera_info"),
            DeclareLaunchArgument("require_cuda", default_value="True"),
            OpaqueFunction(function=_cuda_preflight),
            LogInfo(msg="SN15 pure-vision mapping: OAK stereo+IMU -> Isaac VSLAM map, OAK depth -> nvblox TSDF/ESDF"),
            depthai_driver,
            TimerAction(
                period=oak_startup_delay_s,
                actions=[
                    visual_slam_and_nvblox,
                    vslam_gate,
                    depth_scan_projector,
                    TimerAction(period=vslam_startup_delay_s, actions=[rviz]),
                ],
            ),
        ]
    )
