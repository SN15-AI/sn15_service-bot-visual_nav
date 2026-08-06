from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _static_tf(name: str, x: str, y: str, z: str, yaw: str, child: str) -> Node:
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=[
            "--x",
            x,
            "--y",
            y,
            "--z",
            z,
            "--yaw",
            yaw,
            "--frame-id",
            "base_link",
            "--child-frame-id",
            child,
        ],
    )


def generate_launch_description() -> LaunchDescription:
    use_rviz = LaunchConfiguration("use_rviz")
    laser_x = LaunchConfiguration("laser_x")
    laser_y = LaunchConfiguration("laser_y")
    laser_z = LaunchConfiguration("laser_z")
    laser_yaw = LaunchConfiguration("laser_yaw")
    rviz_config = PathJoinSubstitution([FindPackageShare("sn15_bringup"), "rviz", "sn15_sensor_debug.rviz"])

    rplidar = Node(
        package="rplidar_ros",
        executable="rplidar_composition",
        name="sn15_rplidar",
        output="screen",
        parameters=[
            {
                "serial_port": "/dev/ttyrpl",
                "serial_baudrate": 256000,
                "frame_id": "laser",
                "inverted": False,
                "angle_compensate": False,
            }
        ],
    )

    front_ultrasonic = Node(
        package="sn15_bringup",
        executable="sn15_ultrasonic_serial_bridge",
        name="sn15_front_ultrasonic_serial_bridge",
        output="screen",
        parameters=[
            {
                "port": "/dev/serial/by-id/usb-Waveshare_RP2040_Zero_E6635C469F6E1628-if00",
                "baud": 115200,
                "sensor_names": ["front_right", "front_center", "front_left"],
            }
        ],
    )

    rear_ultrasonic = Node(
        package="sn15_bringup",
        executable="sn15_ultrasonic_serial_bridge",
        name="sn15_rear_ultrasonic_serial_bridge",
        output="screen",
        parameters=[
            {
                "port": "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0",
                "baud": 115200,
                "sensor_names": ["left", "back_left", "middle_back", "back_right", "right"],
            }
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="sn15_sensor_debug_rviz",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("laser_x", default_value="0.34"),
            DeclareLaunchArgument("laser_y", default_value="0.0"),
            DeclareLaunchArgument("laser_z", default_value="0.18"),
            DeclareLaunchArgument("laser_yaw", default_value="3.52"),
            _static_tf("sn15_laser_tf", laser_x, laser_y, laser_z, laser_yaw, "laser"),
            _static_tf("sn15_front_left_ultrasonic_tf", "0.175", "0.14", "0.13", "0.0", "sn15_ultrasonic_front_left"),
            _static_tf("sn15_front_center_ultrasonic_tf", "0.175", "0.0", "0.20", "0.0", "sn15_ultrasonic_front_center"),
            _static_tf("sn15_front_right_ultrasonic_tf", "0.175", "-0.14", "0.13", "0.0", "sn15_ultrasonic_front_right"),
            _static_tf("sn15_left_ultrasonic_tf", "-0.04", "0.24", "0.18", "1.5708", "sn15_ultrasonic_left"),
            _static_tf("sn15_back_left_ultrasonic_tf", "-0.25", "0.18", "0.18", "2.3562", "sn15_ultrasonic_back_left"),
            _static_tf("sn15_middle_back_ultrasonic_tf", "-0.34", "0.0", "0.18", "3.1416", "sn15_ultrasonic_middle_back"),
            _static_tf("sn15_back_right_ultrasonic_tf", "-0.25", "-0.18", "0.18", "-2.3562", "sn15_ultrasonic_back_right"),
            _static_tf("sn15_right_ultrasonic_tf", "-0.04", "-0.24", "0.18", "-1.5708", "sn15_ultrasonic_right"),
            rplidar,
            front_ultrasonic,
            rear_ultrasonic,
            rviz,
        ]
    )
