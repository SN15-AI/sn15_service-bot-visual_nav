from __future__ import annotations

import argparse
import importlib.util
import json
from dataclasses import asdict, dataclass
from pathlib import Path

from sn15_drive.transport_probe import UsbDeviceInfo, probe_transports


CANALYST_USB_VID = "04d8"
CANALYST_USB_PID = "0053"
CANALYST_BITRATE = 500_000
REFERENCE_CHANNEL = 0
REFERENCE_MOTOR_CAN_IDS = ("0x601",)


@dataclass(frozen=True)
class CanalystReference:
    adapter: str
    usb_vid: str
    usb_pid: str
    bitrate: int
    channel: int
    motor_can_ids: tuple[str, ...]
    socketcan_required: bool
    source: str


@dataclass(frozen=True)
class CanalystProbeReport:
    reference: CanalystReference
    library_available: bool
    usb_adapter_present: bool
    matching_usb_devices: list[UsbDeviceInfo]
    safe_to_actuate: bool
    notes: tuple[str, ...]


def probe_canalyst(dev_root: Path = Path("/dev"), sys_root: Path = Path("/sys")) -> CanalystProbeReport:
    transport_report = probe_transports(dev_root=dev_root, sys_root=sys_root)
    matching_usb_devices = [
        device
        for device in transport_report.usb_devices
        if (device.vid or "").lower() == CANALYST_USB_VID and (device.pid or "").lower() == CANALYST_USB_PID
    ]
    library_available = importlib.util.find_spec("canalystii") is not None
    notes = []
    if matching_usb_devices:
        notes.append("CANalyst-II USB adapter detected by VID/PID")
    else:
        notes.append("CANalyst-II USB adapter VID/PID not visible to this process")
    if library_available:
        notes.append("canalystii Python package is importable")
    else:
        notes.append("canalystii Python package is not installed in this environment")
    notes.append("probe is read-only and does not open the CAN adapter or transmit motor frames")

    return CanalystProbeReport(
        reference=CanalystReference(
            adapter="canalystii",
            usb_vid=CANALYST_USB_VID,
            usb_pid=CANALYST_USB_PID,
            bitrate=CANALYST_BITRATE,
            channel=REFERENCE_CHANNEL,
            motor_can_ids=REFERENCE_MOTOR_CAN_IDS,
            socketcan_required=False,
            source="read-only reference from /home/sn15/code/rplidar and project-roast",
        ),
        library_available=library_available,
        usb_adapter_present=bool(matching_usb_devices),
        matching_usb_devices=matching_usb_devices,
        safe_to_actuate=False,
        notes=tuple(notes),
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read-only CANalyst-II drive transport probe.")
    parser.add_argument("--dev-root", type=Path, default=Path("/dev"))
    parser.add_argument("--sys-root", type=Path, default=Path("/sys"))
    args = parser.parse_args(argv)

    report = probe_canalyst(dev_root=args.dev_root, sys_root=args.sys_root)
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
