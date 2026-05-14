from __future__ import annotations

import json
from pathlib import Path
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def luxonis_usb_devices(sys_bus_usb: Path) -> list[dict[str, str]]:
    devices: list[dict[str, str]] = []
    for path in sorted(sys_bus_usb.glob("*")):
        try:
            vendor = (path / "idVendor").read_text(encoding="utf-8").strip().lower()
            product = (path / "idProduct").read_text(encoding="utf-8").strip().lower()
            speed = (path / "speed").read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if vendor != "03e7":
            continue
        product_name = ""
        try:
            product_name = (path / "product").read_text(encoding="utf-8").strip()
        except OSError:
            pass
        devices.append(
            {
                "path": path.name,
                "id": f"{vendor}:{product}",
                "speed": speed,
                "product": product_name,
            }
        )
    return devices


def usb_speed_mbps(speed: str) -> float:
    try:
        return float(speed)
    except ValueError:
        return 0.0


def oak_usb_health(
    devices: list[dict[str, str]],
    *,
    minimum_runtime_speed_mbps: float,
) -> tuple[bool, str, dict[str, object]]:
    runtime = [device for device in devices if device["id"].endswith(":f63b")]
    bootloaders = [device for device in devices if device["id"].endswith(":2485")]
    if runtime:
        slow = [device for device in runtime if usb_speed_mbps(device["speed"]) < minimum_runtime_speed_mbps]
        if slow:
            return (
                False,
                "OAK runtime device is below required USB SuperSpeed",
                {"runtime_devices": runtime, "bootloader_devices": bootloaders, "slow_devices": slow},
            )
        return (
            True,
            "OAK runtime device is on required USB SuperSpeed path",
            {"runtime_devices": runtime, "bootloader_devices": bootloaders},
        )
    if bootloaders:
        return (
            False,
            "OAK is still in bootloader state; runtime device not available",
            {"runtime_devices": runtime, "bootloader_devices": bootloaders},
        )
    return False, "No Luxonis OAK USB device found", {"runtime_devices": [], "bootloader_devices": []}


class OakUsbMonitor(Node):
    def __init__(self) -> None:
        super().__init__("sn15_oak_usb_monitor")
        self.declare_parameter("sys_bus_usb", "/sys/bus/usb/devices")
        self.declare_parameter("minimum_runtime_speed_mbps", 5000.0)
        self.declare_parameter("startup_grace_s", 12.0)
        self.declare_parameter("enforce_estop", True)
        self.declare_parameter("estop_service", "/sn15_safety_gate/estop")
        self.declare_parameter("publish_period_s", 1.0)

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "~/state", qos)
        self._estop_client = self.create_client(Trigger, str(self.get_parameter("estop_service").value))
        self._started_s = monotonic()
        self._estop_requested = False
        self.create_timer(float(self.get_parameter("publish_period_s").value), self._tick)
        self.get_logger().info("SN15 OAK USB monitor started")

    def _tick(self) -> None:
        devices = luxonis_usb_devices(Path(str(self.get_parameter("sys_bus_usb").value)))
        ready, reason, detail = oak_usb_health(
            devices,
            minimum_runtime_speed_mbps=float(self.get_parameter("minimum_runtime_speed_mbps").value),
        )
        in_grace = monotonic() - self._started_s < float(self.get_parameter("startup_grace_s").value)
        fault = not ready and not in_grace
        if fault and bool(self.get_parameter("enforce_estop").value):
            self._request_estop(reason)
        payload = {
            "ready": ready,
            "fault": fault,
            "reason": reason,
            "startup_grace_active": in_grace,
            "estop_requested": self._estop_requested,
            "devices": devices,
            **detail,
        }
        self._state_pub.publish(String(data=json.dumps(payload, sort_keys=True)))
        if fault:
            self.get_logger().error(reason)

    def _request_estop(self, reason: str) -> None:
        if self._estop_requested:
            return
        if not self._estop_client.service_is_ready():
            self.get_logger().error(f"cannot request OAK USB e-stop; service unavailable: {reason}")
            return
        self._estop_requested = True
        self._estop_client.call_async(Trigger.Request())
        self.get_logger().error(f"requested safety gate e-stop: {reason}")


def main() -> None:
    rclpy.init()
    node = OakUsbMonitor()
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
