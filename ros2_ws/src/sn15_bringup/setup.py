from setuptools import find_packages, setup

package_name = "sn15_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/sn15_vision_nav.launch.py"]),
        (
            f"share/{package_name}/config",
            [
                "config/oakd_pro.yaml",
                "config/isaac_vslam.yaml",
                "config/nav2_params.yaml",
                "config/sn15_nvblox.yaml",
                "config/fastdds_no_shm.xml",
            ],
        ),
        (
            f"share/{package_name}/behavior_trees",
            [
                "behavior_trees/sn15_abort_on_stuck.xml",
                "behavior_trees/sn15_through_poses_abort_on_stuck.xml",
                "behavior_trees/sn15_replanning_with_backtrack.xml",
            ],
        ),
        (f"share/{package_name}/rviz", ["rviz/sn15_live.rviz", "rviz/sn15_nav_only.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="SN15",
    maintainer_email="sn15@example.invalid",
    description="ROS 2 bringup for SN15 vision-only navigation.",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "sn15_drive_bridge = sn15_bringup.drive_bridge:main",
            "sn15_run_recorder = sn15_bringup.run_recorder:main",
            "sn15_round_trip_mission = sn15_bringup.round_trip_mission:main",
            "sn15_exploration_mission = sn15_bringup.exploration_mission:main",
            "sn15_safety_gate = sn15_bringup.safety_gate:main",
            "sn15_vslam_gate = sn15_bringup.vslam_gate:main",
            "sn15_navigation_supervisor = sn15_bringup.navigation_supervisor:main",
            "sn15_pointcloud_sanitizer = sn15_bringup.pointcloud_sanitizer:main",
            "sn15_depth_obstacle_scan = sn15_bringup.depth_obstacle_scan:main",
            "sn15_camera_info_sanitizer = sn15_bringup.camera_info_sanitizer:main",
            "sn15_stereo_timestamp_sync = sn15_bringup.stereo_timestamp_sync:main",
            "sn15_disparity_baseline_patch = sn15_bringup.disparity_baseline_patch:main",
            "sn15_mapping_sweep = sn15_bringup.mapping_sweep:main",
            "sn15_coverage_sweep = sn15_bringup.coverage_sweep:main",
            "sn15_gpu_preflight = sn15_bringup.gpu_preflight:main",
            "sn15_learned_freespace_scan = sn15_bringup.learned_freespace_scan:main",
            "sn15_manual_teleop_relay = sn15_bringup.manual_teleop_relay:main",
            "sn15_home_navigator = sn15_bringup.home_navigator:main",
            "sn15_map_odom_anchor = sn15_bringup.map_odom_anchor:main",
            "sn15_robot_footprint_marker = sn15_bringup.robot_footprint_marker:main",
            "sn15_oak_usb_monitor = sn15_bringup.oak_usb_monitor:main",
            "sn15_ultrasonic_serial_bridge = sn15_bringup.ultrasonic_serial_bridge:main",
            "sn15_lifecycle_active_guard = sn15_bringup.lifecycle_active_guard:main",
        ],
    },
)
