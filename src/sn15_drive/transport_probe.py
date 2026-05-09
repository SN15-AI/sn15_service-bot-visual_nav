from __future__ import annotations

import argparse
import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path


@dataclass(frozen=True)
class UsbDeviceInfo:
    sysfs_path: str
    vid: str | None
    pid: str | None
    manufacturer: str | None
    product: str | None
    speed: str | None
    likely_role: str


@dataclass(frozen=True)
class SerialDeviceInfo:
    path: str
    name: str
    driver: str | None
    vid: str | None
    pid: str | None
    manufacturer: str | None
    product: str | None
    likely_role: str


@dataclass(frozen=True)
class CanInterfaceInfo:
    name: str
    state: str | None
    mtu: int | None
    likely_role: str


@dataclass(frozen=True)
class TransportProbeReport:
    usb_devices: list[UsbDeviceInfo]
    serial_ports: list[SerialDeviceInfo]
    can_interfaces: list[CanInterfaceInfo]
    safe_to_actuate: bool
    notes: tuple[str, ...]


def probe_transports(dev_root: Path = Path("/dev"), sys_root: Path = Path("/sys")) -> TransportProbeReport:
    usb_devices = _probe_usb(sys_root)
    serial_ports = _probe_serial(dev_root, sys_root)
    can_interfaces = _probe_can(sys_root)
    notes = []
    canalyst_present = any(device.likely_role == "canalystii_adapter" for device in usb_devices)
    if not serial_ports:
        notes.append("no ttyUSB/ttyACM serial devices visible")
    if not can_interfaces:
        notes.append("no SocketCAN interfaces visible")
    if canalyst_present:
        notes.append("CANalyst-II USB adapter present; this drive stack should use the canalystii library, not SocketCAN")
    return TransportProbeReport(
        usb_devices=usb_devices,
        serial_ports=serial_ports,
        can_interfaces=can_interfaces,
        safe_to_actuate=False,
        notes=tuple(notes),
    )


def _probe_usb(sys_root: Path) -> list[UsbDeviceInfo]:
    usb_root = sys_root / "bus" / "usb" / "devices"
    devices: list[UsbDeviceInfo] = []
    if not usb_root.exists():
        return devices
    for device in sorted(usb_root.iterdir()):
        vid = _read_text(device / "idVendor")
        pid = _read_text(device / "idProduct")
        if vid is None or pid is None:
            continue
        manufacturer = _read_text(device / "manufacturer")
        product = _read_text(device / "product")
        devices.append(
            UsbDeviceInfo(
                sysfs_path=str(device),
                vid=vid,
                pid=pid,
                manufacturer=manufacturer,
                product=product,
                speed=_read_text(device / "speed"),
                likely_role=_classify_usb(vid, pid, product),
            )
        )
    return devices


def _probe_serial(dev_root: Path, sys_root: Path) -> list[SerialDeviceInfo]:
    devices: list[SerialDeviceInfo] = []
    for pattern in ("ttyUSB*", "ttyACM*"):
        for dev_path in sorted(dev_root.glob(pattern)):
            name = dev_path.name
            sys_tty = sys_root / "class" / "tty" / name
            device_path = _resolved_device_path(sys_tty)
            driver = _driver_name(device_path)
            vid = _read_first_existing(device_path, ("idVendor", "../idVendor", "../../idVendor"))
            pid = _read_first_existing(device_path, ("idProduct", "../idProduct", "../../idProduct"))
            manufacturer = _read_first_existing(device_path, ("manufacturer", "../manufacturer", "../../manufacturer"))
            product = _read_first_existing(device_path, ("product", "../product", "../../product"))
            devices.append(
                SerialDeviceInfo(
                    path=str(dev_path),
                    name=name,
                    driver=driver,
                    vid=vid,
                    pid=pid,
                    manufacturer=manufacturer,
                    product=product,
                    likely_role=_classify_serial(driver, vid, pid, product),
                )
            )
    return devices


def _probe_can(sys_root: Path) -> list[CanInterfaceInfo]:
    net_root = sys_root / "class" / "net"
    interfaces: list[CanInterfaceInfo] = []
    if not net_root.exists():
        return interfaces
    for iface in sorted(net_root.iterdir()):
        name = iface.name
        if not name.startswith("can") and not name.startswith("vcan"):
            continue
        mtu = _read_int(iface / "mtu")
        state = _read_text(iface / "operstate")
        interfaces.append(
            CanInterfaceInfo(
                name=name,
                state=state,
                mtu=mtu,
                likely_role="socketcan" if name.startswith("can") else "virtual_socketcan",
            )
        )
    return interfaces


def _resolved_device_path(sys_tty: Path) -> Path:
    device_link = sys_tty / "device"
    if device_link.exists():
        try:
            return device_link.resolve()
        except OSError:
            return device_link
    return sys_tty


def _driver_name(device_path: Path) -> str | None:
    for candidate in (device_path / "driver", device_path.parent / "driver"):
        if candidate.exists():
            try:
                return candidate.resolve().name
            except OSError:
                return candidate.name
    return None


def _read_first_existing(base: Path, relative_paths: tuple[str, ...]) -> str | None:
    for relative in relative_paths:
        value = _read_text(base / relative)
        if value:
            return value
    return None


def _read_text(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8").strip()
    except (FileNotFoundError, NotADirectoryError, PermissionError, OSError):
        return None


def _read_int(path: Path) -> int | None:
    value = _read_text(path)
    if value is None:
        return None
    try:
        return int(value)
    except ValueError:
        return None


def _classify_serial(driver: str | None, vid: str | None, pid: str | None, product: str | None) -> str:
    signature = " ".join(part.lower() for part in (driver, vid, pid, product) if part)
    if "04d8 0053" in signature or "canalyst" in signature:
        return "canalystii_adapter"
    if "can" in signature:
        return "can_adapter"
    if "cp210" in signature or "10c4 ea60" in signature:
        return "usb_uart_candidate"
    if "ch340" in signature or "ch341" in signature or "1a86 7523" in signature:
        return "usb_uart_candidate"
    if "arduino" in signature or "ttyacm" in signature:
        return "microcontroller_candidate"
    return "unknown_serial"


def _classify_usb(vid: str, pid: str, product: str | None) -> str:
    signature = " ".join(part.lower() for part in (vid, pid, product) if part)
    if "04d8 0053" in signature or "canalyst" in signature:
        return "canalystii_adapter"
    if "10c4 ea60" in signature or "cp210" in signature:
        return "usb_uart_candidate"
    if "1a86 7523" in signature or "ch340" in signature or "ch341" in signature:
        return "usb_uart_candidate"
    if "03e7 2485" in signature or "03e7 f63b" in signature or "myriad" in signature or "luxonis" in signature:
        return "oak_camera"
    if "hub" in signature:
        return "usb_hub"
    if "storage" in signature:
        return "storage"
    return "unknown_usb"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read-only SN15 transport discovery.")
    parser.add_argument("--dev-root", type=Path, default=Path("/dev"))
    parser.add_argument("--sys-root", type=Path, default=Path("/sys"))
    args = parser.parse_args(argv)

    report = probe_transports(args.dev_root, args.sys_root)
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
