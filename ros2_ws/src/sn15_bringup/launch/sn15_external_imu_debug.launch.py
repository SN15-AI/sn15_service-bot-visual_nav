from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    port = LaunchConfiguration("port")
    baudrate = LaunchConfiguration("baudrate")
    frame_id = LaunchConfiguration("frame_id")
    imu_x = LaunchConfiguration("imu_x")
    imu_y = LaunchConfiguration("imu_y")
    imu_z = LaunchConfiguration("imu_z")
    imu_yaw = LaunchConfiguration("imu_yaw")

    imu_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="sn15_external_imu_tf",
        arguments=[
            "--x",
            imu_x,
            "--y",
            imu_y,
            "--z",
            imu_z,
            "--yaw",
            imu_yaw,
            "--frame-id",
            "base_link",
            "--child-frame-id",
            frame_id,
        ],
    )

    external_imu = Node(
        package="sn15_bringup",
        executable="sn15_external_imu",
        name="sn15_external_imu",
        output="screen",
        parameters=[
            {
                "port": port,
                "baudrate": baudrate,
                "frame_id": frame_id,
            }
        ],
        remappings=[
            ("data", "/sn15/external_imu/data"),
            ("state", "/sn15/external_imu/state"),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("port", default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"),
            DeclareLaunchArgument("baudrate", default_value="115200"),
            DeclareLaunchArgument("frame_id", default_value="external_imu_link"),
            DeclareLaunchArgument("imu_x", default_value="0.0"),
            DeclareLaunchArgument("imu_y", default_value="0.0"),
            DeclareLaunchArgument("imu_z", default_value="0.20"),
            DeclareLaunchArgument("imu_yaw", default_value="0.0"),
            imu_tf,
            external_imu,
        ]
    )
