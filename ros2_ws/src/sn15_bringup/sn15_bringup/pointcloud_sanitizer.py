from __future__ import annotations

import numpy as np

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from sn15_bringup.pointcloud_sanitizer_core import sanitize_xyz_points


class PointcloudSanitizerNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_pointcloud_sanitizer")
        self.declare_parameter("min_depth_m", 0.12)
        self.declare_parameter("max_depth_m", 3.0)
        self.declare_parameter("voxel_leaf_m", 0.05)
        self.declare_parameter("min_points_per_voxel", 3)
        self.declare_parameter("max_points", 12000)
        self.declare_parameter("log_period_s", 5.0)
        self._pub = self.create_publisher(PointCloud2, "points_out", qos_profile_sensor_data)
        self._sub = self.create_subscription(PointCloud2, "points_in", self._on_points, qos_profile_sensor_data)
        self._last_log_s = 0.0
        self.get_logger().info("SN15 pointcloud sanitizer started")

    def _on_points(self, msg: PointCloud2) -> None:
        try:
            points = point_cloud2.read_points_numpy(msg, field_names=["x", "y", "z"], skip_nans=False)
            if points.dtype.fields:
                points = np.column_stack([points["x"], points["y"], points["z"]])
            filtered = sanitize_xyz_points(
                points,
                min_depth_m=float(self.get_parameter("min_depth_m").value),
                max_depth_m=float(self.get_parameter("max_depth_m").value),
                voxel_leaf_m=float(self.get_parameter("voxel_leaf_m").value),
                min_points_per_voxel=int(self.get_parameter("min_points_per_voxel").value),
                max_points=int(self.get_parameter("max_points").value),
            )
        except Exception as exc:
            self.get_logger().error(f"failed to sanitize pointcloud: {exc}")
            return

        out = point_cloud2.create_cloud_xyz32(msg.header, filtered)
        self._pub.publish(out)
        now_s = self.get_clock().now().nanoseconds / 1_000_000_000.0
        if now_s - self._last_log_s >= float(self.get_parameter("log_period_s").value):
            self._last_log_s = now_s
            self.get_logger().info(
                f"sanitized pointcloud: input={msg.width * msg.height} output={len(filtered)} "
                f"min_depth={float(self.get_parameter('min_depth_m').value):.2f}m "
                f"max_depth={float(self.get_parameter('max_depth_m').value):.2f}m "
                f"voxel_leaf={float(self.get_parameter('voxel_leaf_m').value):.2f}m "
                f"min_points_per_voxel={int(self.get_parameter('min_points_per_voxel').value)}"
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PointcloudSanitizerNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
