from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic, sleep
from typing import Callable, Protocol

from .canalyst_transport import CanFrame, CanalystTransport, CanalystTransportConfig
from .hardware_bringup import DRIVE_ARM_TOKEN
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog


CAN_MONITOR_CONFIRMATION = "CANALYST_PASSIVE_MONITOR"
MAX_MONITOR_DURATION_S = 10.0


class ReceiveTransport(Protocol):
    def open(self) -> None:
        ...

    def receive_frames(self) -> list[CanFrame]:
        ...

    def close(self) -> None:
        ...


@dataclass(frozen=True)
class CanMonitorResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    transmitted_frames: int
    received_frames: tuple[dict[str, object], ...]
    duration_s: float


def run_passive_can_monitor(
    *,
    duration_s: float = 2.0,
    poll_interval_s: float = 0.02,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    transport_factory: Callable[[], ReceiveTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    audit_log: SafetyAuditLog | None = None,
    sleeper: Callable[[float], None] = sleep,
    clock: Callable[[], float] = monotonic,
) -> CanMonitorResult:
    rejection = _validate(duration_s, poll_interval_s, real_hardware, arm_token, real_hardware_confirmation)
    if rejection is not None:
        return _finish(
            audit_log,
            "can_monitor_rejected",
            CanMonitorResult(False, rejection, real_hardware, False, 0, (), duration_s),
        )
    if not real_hardware:
        return _finish(
            audit_log,
            "can_monitor_dry_run",
            CanMonitorResult(True, "dry-run passive monitor; no hardware opened and no frames transmitted", False, False, 0, (), duration_s),
        )

    preflight_result = preflight()
    if not preflight_result.passed:
        return _finish(
            audit_log,
            "can_monitor_rejected",
            CanMonitorResult(False, f"drive preflight failed: {preflight_result.reason}", True, False, 0, (), duration_s),
        )

    transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig())
    opened = False
    received: list[CanFrame] = []
    try:
        transport.open()
        opened = True
        deadline = clock() + duration_s
        while clock() < deadline:
            received.extend(transport.receive_frames())
            sleeper(poll_interval_s)
    finally:
        if opened:
            transport.close()

    return _finish(
        audit_log,
        "can_monitor_real_hardware",
        CanMonitorResult(
            True,
            "passive CAN monitor completed; no frames transmitted",
            True,
            True,
            0,
            _frame_dicts(received),
            duration_s,
        ),
    )


def _validate(duration_s: float, poll_interval_s: float, real_hardware: bool, arm_token: str, confirmation: str) -> str | None:
    if duration_s <= 0 or duration_s > MAX_MONITOR_DURATION_S:
        return f"duration must be > 0 and <= {MAX_MONITOR_DURATION_S:.1f}s"
    if poll_interval_s <= 0:
        return "poll interval must be positive"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and confirmation != CAN_MONITOR_CONFIRMATION:
        return "missing passive monitor confirmation"
    return None


def _frame_dicts(frames: list[CanFrame]) -> tuple[dict[str, object], ...]:
    return tuple(
        {
            "can_id": f"0x{frame.can_id:x}",
            "data": frame.data.hex(),
            "extended": frame.extended,
            "remote": frame.remote,
        }
        for frame in frames
    )


def _finish(audit_log: SafetyAuditLog | None, event: str, result: CanMonitorResult) -> CanMonitorResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={
                "transmitted_frames": result.transmitted_frames,
                "received_frames": list(result.received_frames),
                "duration_s": result.duration_s,
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Passive CANalyst monitor. Opens CAN channel and receives only.")
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--poll-interval", type=float, default=0.02)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {CAN_MONITOR_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_passive_can_monitor(
        duration_s=args.duration,
        poll_interval_s=args.poll_interval,
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        real_hardware_confirmation=args.confirm,
        audit_log=SafetyAuditLog(args.audit_log) if args.audit_log else None,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
