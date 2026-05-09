from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable

from .canalyst_transport import CanFrame, CanalystTransport, CanalystTransportConfig
from .four_inch_canalyst import (
    FakeCanFrameTransport,
    FourInchCanalystDriveBackend,
    FourInchDriveConfig,
    RpmCommand,
    encode_dual_velocity_frame,
)
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog
from .stage_gates import require_successful_stage


DRIVE_ARM_TOKEN = "ARM_SN15_DRIVE"
REAL_HARDWARE_CONFIRMATION = "CANALYST_ZERO_ONLY"


@dataclass(frozen=True)
class BringupResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    frames: tuple[dict[str, str], ...]


def run_zero_velocity_bringup(
    *,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    transport_factory: Callable[[], CanalystTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    audit_log: SafetyAuditLog | None = None,
) -> BringupResult:
    zero_frame = encode_dual_velocity_frame(RpmCommand(0, 0), FourInchDriveConfig().motor_can_id)
    if not real_hardware:
        transport = FakeCanFrameTransport()
        FourInchCanalystDriveBackend(transport).stop()
        return _finish(
            audit_log,
            "zero_bringup_dry_run",
            BringupResult(
            accepted=True,
            reason="dry-run zero frame encoded; no hardware opened",
            real_hardware=False,
            opened_hardware=False,
            frames=_frame_dicts(transport.frames),
            ),
        )

    if arm_token != DRIVE_ARM_TOKEN:
        return _rejected("invalid arm token", real_hardware=True, audit_log=audit_log)
    if real_hardware_confirmation != REAL_HARDWARE_CONFIRMATION:
        return _rejected("missing real hardware confirmation", real_hardware=True, audit_log=audit_log)
    if audit_log is None:
        return _rejected("real hardware zero bring-up requires --audit-log", real_hardware=True, audit_log=None)
    gate = require_successful_stage(audit_log.path, "adapter_health_real_hardware")
    if not gate.passed:
        return _rejected(f"stage gate failed: {gate.reason}", real_hardware=True, audit_log=audit_log)
    preflight_result = preflight()
    if not preflight_result.passed:
        return _rejected(f"drive preflight failed: {preflight_result.reason}", real_hardware=True, audit_log=audit_log)

    transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig())
    opened = False
    try:
        transport.open()
        opened = True
        FourInchCanalystDriveBackend(transport).stop()
    finally:
        if opened:
            transport.close()

    return _finish(
        audit_log,
        "zero_bringup_real_hardware",
        BringupResult(
        accepted=True,
        reason="sent zero-velocity frame only; no enable/start sequence sent",
        real_hardware=True,
        opened_hardware=True,
        frames=_frame_dicts((zero_frame,)),
        ),
    )


def _rejected(reason: str, *, real_hardware: bool, audit_log: SafetyAuditLog | None = None) -> BringupResult:
    return _finish(
        audit_log,
        "zero_bringup_rejected",
        BringupResult(
        accepted=False,
        reason=reason,
        real_hardware=real_hardware,
        opened_hardware=False,
        frames=(),
        ),
    )


def _finish(audit_log: SafetyAuditLog | None, event: str, result: BringupResult) -> BringupResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={"frames": list(result.frames)},
        )
    return result


def _frame_dicts(frames: tuple[CanFrame, ...] | list[CanFrame]) -> tuple[dict[str, str], ...]:
    return tuple({"can_id": f"0x{frame.can_id:x}", "data": frame.data.hex()} for frame in frames)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Guarded CANalyst hardware bring-up.")
    parser.add_argument("--real-hardware", action="store_true", help="Open CANalyst and send one zero-velocity frame.")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {REAL_HARDWARE_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_zero_velocity_bringup(
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        real_hardware_confirmation=args.confirm,
        audit_log=SafetyAuditLog(args.audit_log) if args.audit_log else None,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
