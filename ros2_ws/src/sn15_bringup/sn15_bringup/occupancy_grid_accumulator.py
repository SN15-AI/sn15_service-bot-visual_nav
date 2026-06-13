from __future__ import annotations

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from sn15_bringup.occupancy_grid_accumulator_core import AccumulatedGrid, GridSpec, merge_occupancy_grid


class OccupancyGridAccumulator(Node):
    def __init__(self) -> None:
        super().__init__("sn15_occupancy_grid_accumulator")
        self.declare_parameter("input_topic", "/nvblox_node/static_occupancy_grid")
        self.declare_parameter("output_topic", "/sn15/accumulated_oak_map")
        self.declare_parameter("occupied_threshold", 50)
        self.declare_parameter("log_period_s", 5.0)

        self._accumulated: AccumulatedGrid | None = None
        self._last_log_s = 0.0
        self._frame_id = "map"

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._publisher = self.create_publisher(OccupancyGrid, str(self.get_parameter("output_topic").value), output_qos)
        self.create_subscription(OccupancyGrid, str(self.get_parameter("input_topic").value), self._on_grid, input_qos)
        self.get_logger().info(
            f"SN15 occupancy grid accumulator ready: "
            f"{self.get_parameter('input_topic').value} -> {self.get_parameter('output_topic').value}"
        )

    def _on_grid(self, msg: OccupancyGrid) -> None:
        spec = GridSpec(
            resolution=float(msg.info.resolution),
            width=int(msg.info.width),
            height=int(msg.info.height),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
        )
        try:
            self._accumulated = merge_occupancy_grid(
                self._accumulated,
                spec,
                tuple(int(v) for v in msg.data),
                occupied_threshold=int(self.get_parameter("occupied_threshold").value),
            )
        except Exception as exc:
            self.get_logger().error(f"failed to merge occupancy grid: {exc}")
            return

        self._frame_id = msg.header.frame_id or self._frame_id
        self._publish(msg)

    def _publish(self, source: OccupancyGrid) -> None:
        if self._accumulated is None:
            return
        out = OccupancyGrid()
        out.header.stamp = source.header.stamp
        out.header.frame_id = self._frame_id
        out.info.map_load_time = source.info.map_load_time
        out.info.resolution = self._accumulated.spec.resolution
        out.info.width = self._accumulated.spec.width
        out.info.height = self._accumulated.spec.height
        out.info.origin.position.x = self._accumulated.spec.origin_x
        out.info.origin.position.y = self._accumulated.spec.origin_y
        out.info.origin.orientation.w = 1.0
        out.data = list(self._accumulated.data)
        self._publisher.publish(out)

        now_s = self.get_clock().now().nanoseconds / 1e9
        if now_s - self._last_log_s >= float(self.get_parameter("log_period_s").value):
            self._last_log_s = now_s
            self.get_logger().info(
                "accumulated map "
                f"{out.info.width}x{out.info.height} cells "
                f"origin=({out.info.origin.position.x:.2f}, {out.info.origin.position.y:.2f})"
            )


def main() -> None:
    rclpy.init()
    node = OccupancyGridAccumulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
