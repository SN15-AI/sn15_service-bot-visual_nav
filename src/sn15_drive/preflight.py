from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

from .canalyst_probe import CANALYST_BITRATE, REFERENCE_CHANNEL, REFERENCE_MOTOR_CAN_IDS, CanalystProbeReport, probe_canalyst


@dataclass(frozen=True)
class DrivePreflightResult:
    passed: bool
    reason: str
    adapter_present: bool
    library_available: bool
    expected_bitrate: int
    expected_channel: int
    expected_motor_can_ids: tuple[str, ...]
    safe_to_actuate: bool
    notes: tuple[str, ...]


def run_drive_preflight(
    dev_root: Path = Path("/dev"),
    sys_root: Path = Path("/sys"),
    probe_report: CanalystProbeReport | None = None,
) -> DrivePreflightResult:
    report = probe_report or probe_canalyst(dev_root=dev_root, sys_root=sys_root)
    failures = []
    if not report.usb_adapter_present:
        failures.append("CANalyst-II USB adapter is not visible")
    if not report.library_available:
        failures.append("canalystii Python package is not importable")
    passed = not failures
    return DrivePreflightResult(
        passed=passed,
        reason="passed" if passed else "; ".join(failures),
        adapter_present=report.usb_adapter_present,
        library_available=report.library_available,
        expected_bitrate=CANALYST_BITRATE,
        expected_channel=REFERENCE_CHANNEL,
        expected_motor_can_ids=REFERENCE_MOTOR_CAN_IDS,
        safe_to_actuate=False,
        notes=report.notes,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read-only drive hardware preflight.")
    parser.add_argument("--dev-root", type=Path, default=Path("/dev"))
    parser.add_argument("--sys-root", type=Path, default=Path("/sys"))
    args = parser.parse_args(argv)

    result = run_drive_preflight(dev_root=args.dev_root, sys_root=args.sys_root)
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
