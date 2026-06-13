from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path


@dataclass(frozen=True)
class DiagnosticResult:
    ok: bool
    name: str
    detail: str


def check_usb_bus() -> DiagnosticResult:
    usb_path = Path("/dev/bus/usb")
    if not usb_path.exists():
        return DiagnosticResult(
            ok=False,
            name="usb_bus",
            detail="/dev/bus/usb is not visible to this process",
        )
    devices = list(usb_path.glob("*/*"))
    return DiagnosticResult(
        ok=bool(devices),
        name="usb_bus",
        detail=f"visible USB device nodes: {len(devices)}",
    )


def check_depthai_devices() -> DiagnosticResult:
    try:
        import depthai as dai
    except ImportError as exc:
        return DiagnosticResult(False, "depthai", f"DepthAI import failed: {exc}")

    try:
        devices = dai.Device.getAllAvailableDevices()
    except RuntimeError as exc:
        return DiagnosticResult(False, "depthai", f"DepthAI enumeration failed: {exc}")

    return DiagnosticResult(
        ok=bool(devices),
        name="depthai",
        detail=f"available OAK devices: {len(devices)}; {', '.join(str(device) for device in devices)}",
    )


def check_depthai_booted_usb_speed(expected_speed: str = "SUPER") -> DiagnosticResult:
    try:
        import depthai as dai
    except ImportError as exc:
        return DiagnosticResult(False, "depthai_usb_speed", f"DepthAI import failed: {exc}")

    expected_speed = expected_speed.upper()
    speed_enum = getattr(dai.UsbSpeed, expected_speed, None)
    device_args = [dai.OpenVINO.VERSION_UNIVERSAL]
    if speed_enum is not None:
        device_args.append(speed_enum)

    try:
        with dai.Device(*device_args) as device:
            speed = str(device.getUsbSpeed())
            mxid = device.getMxId()
    except RuntimeError as exc:
        return DiagnosticResult(
            False,
            "depthai_usb_speed",
            f"could not boot/open OAK device from this process: {exc}",
        )

    return DiagnosticResult(
        ok=expected_speed in speed,
        name="depthai_usb_speed",
        detail=f"mxid={mxid}; booted_usb_speed={speed}; expected={expected_speed}",
    )


def check_nvidia_gpu() -> DiagnosticResult:
    if shutil.which("nvidia-smi") is None:
        return DiagnosticResult(False, "nvidia_gpu", "nvidia-smi not found")

    result = subprocess.run(
        ["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"],
        check=False,
        capture_output=True,
        text=True,
        timeout=5,
    )
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip() or f"nvidia-smi exited {result.returncode}"
        return DiagnosticResult(False, "nvidia_gpu", detail)
    return DiagnosticResult(True, "nvidia_gpu", result.stdout.strip())


def check_cuda_python() -> DiagnosticResult:
    try:
        import torch
    except ImportError:
        return DiagnosticResult(False, "cuda_python", "torch is not installed; CUDA runtime not checked")

    if not torch.cuda.is_available():
        return DiagnosticResult(False, "cuda_python", "torch is installed but CUDA is not available")
    return DiagnosticResult(True, "cuda_python", f"CUDA device: {torch.cuda.get_device_name(0)}")


def run_diagnostics(expected_depthai_usb_speed: str = "SUPER") -> list[DiagnosticResult]:
    return [
        check_usb_bus(),
        check_depthai_devices(),
        check_depthai_booted_usb_speed(expected_depthai_usb_speed),
        check_nvidia_gpu(),
        check_cuda_python(),
    ]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check SN15 robot runtime hardware visibility.")
    parser.add_argument(
        "--expected-depthai-usb-speed",
        default=os.environ.get("SN15_EXPECTED_DEPTHAI_USB_SPEED", "SUPER"),
        choices=("LOW", "FULL", "HIGH", "SUPER", "SUPER_PLUS"),
    )
    args = parser.parse_args(argv)
    results = run_diagnostics(args.expected_depthai_usb_speed)
    print(json.dumps([asdict(result) for result in results], indent=2, sort_keys=True))
    return 0 if all(result.ok for result in results[:3]) else 2


if __name__ == "__main__":
    raise SystemExit(main())
