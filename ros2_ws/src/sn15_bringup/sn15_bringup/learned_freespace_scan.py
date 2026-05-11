from __future__ import annotations

from dataclasses import asdict
import json
from time import monotonic

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from sn15_bringup.learned_freespace_scan_core import (
    LearnedFreespaceScanConfig,
    OccupancyGridSpec,
    occupancy_grid_to_scan,
)


class LearnedFreespaceScanNode(Node):
    def __init__(self) -> None:
        super().__init__("sn15_learned_freespace_scan")
        self._declare_parameters()
        self.config = self._read_config()
        self.config.validate()
        sensor_qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._scan_pub = self.create_publisher(LaserScan, "scan", sensor_qos)
        self._state_pub = self.create_publisher(String, "state", state_qos)
        self._grid_sub = self.create_subscription(OccupancyGrid, "occupancy_grid", self._on_grid, sensor_qos)
        self._frames = 0
        self._last_valid_s: float | None = None
        self.get_logger().info("SN15 learned freespace occupancy-grid adapter started")

    def _declare_parameters(self) -> None:
        self.declare_parameter("output_frame", "base_link")
        self.declare_parameter("angle_min_rad", -1.20)
        self.declare_parameter("angle_max_rad", 1.20)
        self.declare_parameter("angle_increment_rad", 0.01)
        self.declare_parameter("range_min_m", 0.10)
        self.declare_parameter("range_max_m", 3.00)
        self.declare_parameter("occupied_threshold", 65)
        self.declare_parameter("unknown_is_obstacle", False)
        self.declare_parameter("min_occupied_cells", 1)
        self.declare_parameter("min_free_cells", 20)
        self.declare_parameter("scan_time", 0.0667)

    def _read_config(self) -> LearnedFreespaceScanConfig:
        return LearnedFreespaceScanConfig(
            output_frame=str(self.get_parameter("output_frame").value),
            angle_min_rad=float(self.get_parameter("angle_min_rad").value),
            angle_max_rad=float(self.get_parameter("angle_max_rad").value),
            angle_increment_rad=float(self.get_parameter("angle_increment_rad").value),
            range_min_m=float(self.get_parameter("range_min_m").value),
            range_max_m=float(self.get_parameter("range_max_m").value),
            occupied_threshold=int(self.get_parameter("occupied_threshold").value),
            unknown_is_obstacle=bool(self.get_parameter("unknown_is_obstacle").value),
            min_occupied_cells=int(self.get_parameter("min_occupied_cells").value),
            min_free_cells=int(self.get_parameter("min_free_cells").value),
        )

    def _on_grid(self, msg: OccupancyGrid) -> None:
        spec = OccupancyGridSpec(
            width=int(msg.info.width),
            height=int(msg.info.height),
            resolution_m=float(msg.info.resolution),
            origin_x_m=float(msg.info.origin.position.x),
            origin_y_m=float(msg.info.origin.position.y),
            frame_id=str(msg.header.frame_id),
            data=tuple(int(value) for value in msg.data),
        )
        try:
            result = occupancy_grid_to_scan(spec, self.config)
        except Exception as exc:
            self.get_logger().error(f"failed to convert learned freespace grid: {exc}")
            self._publish_state(False, f"conversion failed: {exc}", None)
            return

        if result.valid:
            scan = LaserScan()
            scan.header.stamp = msg.header.stamp
            scan.header.frame_id = self.config.output_frame
            scan.angle_min = self.config.angle_min_rad
            scan.angle_max = self.config.angle_max_rad
            scan.angle_increment = self.config.angle_increment_rad
            scan.time_increment = 0.0
            scan.scan_time = float(self.get_parameter("scan_time").value)
            scan.range_min = self.config.range_min_m
            scan.range_max = self.config.range_max_m
            scan.ranges = list(result.ranges)
            self._scan_pub.publish(scan)
            self._last_valid_s = monotonic()

        self._frames += 1
        self._publish_state(result.valid, result.reason, result)
        if self._frames % 60 == 0:
            self.get_logger().info(
                "learned freespace grid stats: "
                f"valid={result.valid} free={result.free_cells} occupied={result.occupied_cells} "
                f"used_occupied={result.used_occupied_cells} unknown={result.unknown_cells}"
            )

    def _publish_state(self, valid: bool, reason: str, result: object | None) -> None:
        payload = {
            "ready": valid,
            "reason": reason,
            "last_valid_age_s": None if self._last_valid_s is None else max(0.0, monotonic() - self._last_valid_s),
            "config": asdict(self.config),
        }
        if result is not None:
            payload["grid"] = {
                "free_cells": getattr(result, "free_cells", 0),
                "occupied_cells": getattr(result, "occupied_cells", 0),
                "unknown_cells": getattr(result, "unknown_cells", 0),
                "used_occupied_cells": getattr(result, "used_occupied_cells", 0),
            }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LearnedFreespaceScanNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
