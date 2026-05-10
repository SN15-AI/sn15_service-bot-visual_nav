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


def generate_launch_description() -> LaunchDescription:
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
                "health_period_s": 0.5,
            }
        ],
        remappings=[
            ("raw_odometry", "/visual_slam/tracking/odometry"),
            ("status", "/visual_slam/status"),
            ("odometry", "/sn15_vslam_gate/odometry"),
            ("health", "/sn15_vslam_gate/health"),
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
        package="depthimage_to_laserscan",
        executable="depthimage_to_laserscan_node",
        name="sn15_depth_scan_projector",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_nav2, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "scan_time": 0.0667,
                "range_min": 0.20,
                "range_max": 2.5,
                "scan_height": 32,
                "output_frame": "oak_rgb_camera_frame",
            }
        ],
        remappings=[
            ("depth", "/oak/stereo/image_raw"),
            ("depth_camera_info", "/oak/stereo/camera_info"),
            ("scan", "/oak/rgbd/scan"),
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
            }
        ],
        remappings=[
            ("cmd_vel_in", "/cmd_vel"),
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

    navigation_supervisor = Node(
        package="sn15_bringup",
        executable="sn15_navigation_supervisor",
        name="sn15_navigation_supervisor",
        output="screen",
        condition=IfCondition(PythonExpression(["'", use_nav2, "'.lower() in ['true', '1', 'yes']"])),
        parameters=[
            {
                "vslam_health_timeout_s": 1.0,
                "perception_timeout_s": 0.75,
                "perception_topic": "/oak/rgbd/scan",
                "perception_type": "scan",
                "costmap_timeout_s": 1.5,
                "require_costmap": True,
                "estop_on_unready_after_ready": True,
                "period_s": 0.2,
                "state_publish_period_s": 0.5,
            }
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
            DeclareLaunchArgument("use_rviz", default_value="False"),
            DeclareLaunchArgument("enable_run_recorder", default_value="False"),
            DeclareLaunchArgument("recorder_output_dir", default_value="data/runs/ros_blackbox"),
            DeclareLaunchArgument("oak_enable_color", default_value="False"),
            DeclareLaunchArgument("oak_enable_pointcloud", default_value="False"),
            DeclareLaunchArgument("recorder_record_images", default_value="False"),
            DeclareLaunchArgument("drive_startup_delay_s", default_value="6.0"),
            DeclareLaunchArgument("oak_startup_delay_s", default_value="8.0"),
            DeclareLaunchArgument("vslam_startup_delay_s", default_value="6.0"),
            DeclareLaunchArgument("vslam_enable_imu_fusion", default_value="False"),
            DeclareLaunchArgument("vslam_enable_image_denoising", default_value="False"),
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
                                    LogInfo(msg="SN15 VSLAM startup window complete; safety gate is already running; starting Nav2, mission, recorder, and RViz"),
                                    depth_scan_projector,
                                    nav2,
                                    navigation_supervisor,
                                    round_trip_mission,
                                    run_recorder,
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
                        LogInfo(msg="sn15_drive_bridge exited; shutting down launch to fail closed"),
                        EmitEvent(event=Shutdown(reason="sn15_drive_bridge exited")),
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=visual_slam,
                    on_exit=[
                        LogInfo(msg="visual_slam_launch_container exited; shutting down launch to fail closed"),
                        EmitEvent(event=Shutdown(reason="visual_slam_launch_container exited")),
                    ],
                )
            ),
        ]
    )
