from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Protocol

from .canalyst_transport import CanalystTransport, CanalystTransportConfig
from .hardware_bringup import DRIVE_ARM_TOKEN
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog


ADAPTER_HEALTH_CONFIRMATION = "CANALYST_OPEN_CLOSE"


class OpenCloseTransport(Protocol):
    def open(self) -> None:
        ...

    def close(self) -> None:
        ...


@dataclass(frozen=True)
class AdapterHealthResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    sent_motor_frames: bool
    preflight_passed: bool


def run_adapter_health_check(
    *,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    transport_factory: Callable[[], OpenCloseTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    audit_log: SafetyAuditLog | None = None,
) -> AdapterHealthResult:
    if not real_hardware:
        return _finish(
            audit_log,
            "adapter_health_dry_run",
            AdapterHealthResult(
                accepted=True,
                reason="dry-run adapter health check; no hardware opened and no motor frames sent",
                real_hardware=False,
                opened_hardware=False,
                sent_motor_frames=False,
                preflight_passed=False,
            ),
        )

    if arm_token != DRIVE_ARM_TOKEN:
        return _rejected("invalid arm token", audit_log)
    if real_hardware_confirmation != ADAPTER_HEALTH_CONFIRMATION:
        return _rejected("missing real hardware confirmation", audit_log)

    preflight_result = preflight()
    if not preflight_result.passed:
        return _finish(
            audit_log,
            "adapter_health_rejected",
            AdapterHealthResult(
                accepted=False,
                reason=f"drive preflight failed: {preflight_result.reason}",
                real_hardware=True,
                opened_hardware=False,
                sent_motor_frames=False,
                preflight_passed=False,
            ),
        )

    transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig())
    opened = False
    try:
        transport.open()
        opened = True
    finally:
        if opened:
            transport.close()

    return _finish(
        audit_log,
        "adapter_health_real_hardware",
        AdapterHealthResult(
            accepted=True,
            reason="opened and closed CANalyst channel; no motor frames sent",
            real_hardware=True,
            opened_hardware=True,
            sent_motor_frames=False,
            preflight_passed=True,
        ),
    )


def _rejected(reason: str, audit_log: SafetyAuditLog | None) -> AdapterHealthResult:
    return _finish(
        audit_log,
        "adapter_health_rejected",
        AdapterHealthResult(
            accepted=False,
            reason=reason,
            real_hardware=True,
            opened_hardware=False,
            sent_motor_frames=False,
            preflight_passed=False,
        ),
    )


def _finish(audit_log: SafetyAuditLog | None, event: str, result: AdapterHealthResult) -> AdapterHealthResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={
                "sent_motor_frames": result.sent_motor_frames,
                "preflight_passed": result.preflight_passed,
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Guarded CANalyst adapter open/close health check.")
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {ADAPTER_HEALTH_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_adapter_health_check(
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        real_hardware_confirmation=args.confirm,
        audit_log=SafetyAuditLog(args.audit_log) if args.audit_log else None,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
