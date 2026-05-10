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
                "config/fastdds_no_shm.xml",
            ],
        ),
        (
            f"share/{package_name}/behavior_trees",
            [
                "behavior_trees/sn15_abort_on_stuck.xml",
                "behavior_trees/sn15_through_poses_abort_on_stuck.xml",
            ],
        ),
        (f"share/{package_name}/rviz", ["rviz/sn15_live.rviz"]),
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
            "sn15_safety_gate = sn15_bringup.safety_gate:main",
            "sn15_vslam_gate = sn15_bringup.vslam_gate:main",
            "sn15_navigation_supervisor = sn15_bringup.navigation_supervisor:main",
            "sn15_pointcloud_sanitizer = sn15_bringup.pointcloud_sanitizer:main",
            "sn15_gpu_preflight = sn15_bringup.gpu_preflight:main",
        ],
    },
)
