from __future__ import annotations

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class RobotFootprintMarker(Node):
    def __init__(self) -> None:
        super().__init__("sn15_robot_footprint_marker")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("topic", "/sn15/robot_footprint_marker")
        self.declare_parameter("length_m", 0.60)
        self.declare_parameter("width_m", 0.45)
        self.declare_parameter("center_x_m", 0.0)
        self.declare_parameter("center_y_m", 0.0)
        self.declare_parameter("yaw_rad", 0.0)
        self.declare_parameter("publish_period_s", 0.10)

        topic = str(self.get_parameter("topic").value)
        self._frame_id = str(self.get_parameter("frame_id").value)
        self._length_m = float(self.get_parameter("length_m").value)
        self._width_m = float(self.get_parameter("width_m").value)
        self._center_x_m = float(self.get_parameter("center_x_m").value)
        self._center_y_m = float(self.get_parameter("center_y_m").value)
        self._yaw_rad = float(self.get_parameter("yaw_rad").value)
        self._publisher = self.create_publisher(MarkerArray, topic, 1)
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._publish)
        self.get_logger().info(
            f"publishing SN15 robot footprint marker {self._length_m:.2f}m x {self._width_m:.2f}m "
            f"in {self._frame_id} on {topic}"
        )

    def _publish(self) -> None:
        latest_transform = Time(sec=0, nanosec=0)
        half_length = 0.5 * self._length_m
        half_width = 0.5 * self._width_m
        front_x = half_length
        back_x = -half_length
        left_y = half_width
        right_y = -half_width
        yaw_z = math.sin(0.5 * self._yaw_rad)
        yaw_w = math.cos(0.5 * self._yaw_rad)

        body = Marker()
        body.header.frame_id = self._frame_id
        body.header.stamp = latest_transform
        body.ns = "sn15_robot_body"
        body.id = 1
        body.type = Marker.CUBE
        body.action = Marker.ADD
        body.pose.position.x = self._center_x_m
        body.pose.position.y = self._center_y_m
        body.pose.position.z = 0.20
        body.pose.orientation.z = yaw_z
        body.pose.orientation.w = yaw_w
        body.scale.x = self._length_m
        body.scale.y = self._width_m
        body.scale.z = 0.08
        body.color.r = 0.0
        body.color.g = 0.70
        body.color.b = 1.0
        body.color.a = 0.60
        body.frame_locked = True

        outline = Marker()
        outline.header.frame_id = self._frame_id
        outline.header.stamp = latest_transform
        outline.ns = "sn15_robot_outline"
        outline.id = 2
        outline.type = Marker.LINE_STRIP
        outline.action = Marker.ADD
        outline.pose.position.x = self._center_x_m
        outline.pose.position.y = self._center_y_m
        outline.pose.orientation.z = yaw_z
        outline.pose.orientation.w = yaw_w
        outline.scale.x = 0.08
        outline.color.r = 0.0
        outline.color.g = 0.95
        outline.color.b = 1.0
        outline.color.a = 1.0
        outline.frame_locked = True
        outline.points = [
            Point(x=front_x, y=left_y, z=0.30),
            Point(x=front_x, y=right_y, z=0.30),
            Point(x=back_x, y=right_y, z=0.30),
            Point(x=back_x, y=left_y, z=0.30),
            Point(x=front_x, y=left_y, z=0.30),
        ]

        front_edge = Marker()
        front_edge.header.frame_id = self._frame_id
        front_edge.header.stamp = latest_transform
        front_edge.ns = "sn15_robot_front"
        front_edge.id = 3
        front_edge.type = Marker.LINE_STRIP
        front_edge.action = Marker.ADD
        front_edge.pose.position.x = self._center_x_m
        front_edge.pose.position.y = self._center_y_m
        front_edge.pose.orientation.z = yaw_z
        front_edge.pose.orientation.w = yaw_w
        front_edge.scale.x = 0.10
        front_edge.color.r = 1.0
        front_edge.color.g = 0.35
        front_edge.color.b = 0.05
        front_edge.color.a = 1.0
        front_edge.frame_locked = True
        front_edge.points = [
            Point(x=front_x, y=left_y, z=0.34),
            Point(x=front_x, y=right_y, z=0.34),
        ]

        heading = Marker()
        heading.header.frame_id = self._frame_id
        heading.header.stamp = latest_transform
        heading.ns = "sn15_robot_heading"
        heading.id = 4
        heading.type = Marker.ARROW
        heading.action = Marker.ADD
        heading.pose.position.x = self._center_x_m
        heading.pose.position.y = self._center_y_m
        heading.pose.orientation.z = yaw_z
        heading.pose.orientation.w = yaw_w
        heading.scale.x = 0.06
        heading.scale.y = 0.12
        heading.scale.z = 0.12
        heading.color.r = 1.0
        heading.color.g = 0.85
        heading.color.b = 0.0
        heading.color.a = 1.0
        heading.frame_locked = True
        heading.points = [
            Point(x=0.0, y=0.0, z=0.38),
            Point(x=front_x + 0.22, y=0.0, z=0.38),
        ]

        halo = Marker()
        halo.header.frame_id = self._frame_id
        halo.header.stamp = latest_transform
        halo.ns = "sn15_robot_halo"
        halo.id = 5
        halo.type = Marker.LINE_STRIP
        halo.action = Marker.ADD
        halo.pose.position.x = self._center_x_m
        halo.pose.position.y = self._center_y_m
        halo.pose.orientation.z = yaw_z
        halo.pose.orientation.w = yaw_w
        halo.scale.x = 0.06
        halo.color.r = 1.0
        halo.color.g = 1.0
        halo.color.b = 1.0
        halo.color.a = 0.95
        halo.frame_locked = True
        radius_m = 0.45
        halo.points = [
            Point(
                x=radius_m * math.cos(i * math.tau / 20.0),
                y=radius_m * math.sin(i * math.tau / 20.0),
                z=0.42,
            )
            for i in range(21)
        ]

        self._publisher.publish(MarkerArray(markers=[body, outline, front_edge, heading, halo]))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = RobotFootprintMarker()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
