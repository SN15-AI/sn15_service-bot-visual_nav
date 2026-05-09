from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic, sleep
from typing import Callable, Protocol

from .canalyst_transport import CanFrame, CanalystTransport, CanalystTransportConfig
from .four_inch_canalyst import FourInchCanalystDriveBackend, FourInchDriveConfig, send_motor_disable, send_motor_enable_sequence
from .hardware_bringup import DRIVE_ARM_TOKEN
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog


STATUS_QUERY_CONFIRMATION = "CANALYST_STATUS_QUERY"
ENABLED_STATUS_QUERY_CONFIRMATION = "CANALYST_ENABLED_STATUS_QUERY"


class QueryTransport(Protocol):
    def open(self) -> None:
        ...

    def send_frame(self, frame: CanFrame) -> object:
        ...

    def receive_frames(self) -> list[CanFrame]:
        ...

    def close(self) -> None:
        ...


@dataclass(frozen=True)
class StatusQueryResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    transmitted_frames: tuple[dict[str, object], ...]
    received_frames: tuple[dict[str, object], ...]
    duration_s: float
    enable_driver: bool


def status_query_frames(motor_can_id: int = 0x601) -> tuple[CanFrame, ...]:
    return (
        CanFrame(motor_can_id, bytes((0x40, 0x41, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00))),  # statusword 0x6041:00
        CanFrame(motor_can_id, bytes((0x43, 0x64, 0x60, 0x01, 0x00, 0x00, 0x00, 0x00))),  # left actual position
        CanFrame(motor_can_id, bytes((0x43, 0x64, 0x60, 0x02, 0x00, 0x00, 0x00, 0x00))),  # right actual position
    )


def run_status_query(
    *,
    duration_s: float = 0.5,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    enable_driver: bool = False,
    enable_driver_confirmation: str = "",
    transport_factory: Callable[[], QueryTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    audit_log: SafetyAuditLog | None = None,
    sleeper: Callable[[float], None] = sleep,
    clock: Callable[[], float] = monotonic,
) -> StatusQueryResult:
    rejection = _validate(duration_s, real_hardware, arm_token, real_hardware_confirmation, enable_driver, enable_driver_confirmation)
    queries = status_query_frames(FourInchDriveConfig().motor_can_id)
    if rejection is not None:
        return _finish(
            audit_log,
            "status_query_rejected",
            StatusQueryResult(False, rejection, real_hardware, False, (), (), duration_s, enable_driver),
        )
    if not real_hardware:
        return _finish(
            audit_log,
            "status_query_dry_run",
            StatusQueryResult(
                True,
                "dry-run status query encoded; no hardware opened",
                False,
                False,
                _frame_dicts(queries),
                (),
                duration_s,
                enable_driver,
            ),
        )

    preflight_result = preflight()
    if not preflight_result.passed:
        return _finish(
            audit_log,
            "status_query_rejected",
            StatusQueryResult(False, f"drive preflight failed: {preflight_result.reason}", True, False, (), (), duration_s, enable_driver),
        )

    transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig())
    received: list[CanFrame] = []
    opened = False
    error_reason: str | None = None
    try:
        transport.open()
        opened = True
        if enable_driver:
            send_motor_enable_sequence(transport)
            FourInchCanalystDriveBackend(transport).stop()
            sleeper(0.05)
        for query in queries:
            transport.send_frame(query)
            sleeper(0.02)
            received.extend(transport.receive_frames())
        deadline = clock() + duration_s
        while clock() < deadline:
            received.extend(transport.receive_frames())
            sleeper(0.02)
    except Exception as exc:
        error_reason = f"status query failed: {type(exc).__name__}: {exc}"
    finally:
        if opened:
            try:
                if enable_driver:
                    try:
                        FourInchCanalystDriveBackend(transport).stop()
                    except Exception as exc:
                        if error_reason is None:
                            error_reason = f"status query stop failed: {type(exc).__name__}: {exc}"
                    try:
                        send_motor_disable(transport)
                    except Exception as exc:
                        if error_reason is None:
                            error_reason = f"status query disable failed: {type(exc).__name__}: {exc}"
            finally:
                try:
                    transport.close()
                except Exception as exc:
                    if error_reason is None:
                        error_reason = f"status query close failed: {type(exc).__name__}: {exc}"

    if error_reason is not None:
        return _finish(
            audit_log,
            "status_query_failed",
            StatusQueryResult(
                False,
                error_reason,
                True,
                opened,
                _frame_dicts(queries),
                _frame_dicts(received),
                duration_s,
                enable_driver,
            ),
        )

    return _finish(
        audit_log,
        "status_query_real_hardware",
        StatusQueryResult(
            True,
            "status query completed; no motion frames transmitted",
            True,
            True,
            _frame_dicts(queries),
            _frame_dicts(received),
            duration_s,
            enable_driver,
        ),
    )


def _validate(
    duration_s: float,
    real_hardware: bool,
    arm_token: str,
    confirmation: str,
    enable_driver: bool,
    enable_confirmation: str,
) -> str | None:
    if duration_s <= 0 or duration_s > 5.0:
        return "duration must be > 0 and <= 5.0s"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and confirmation != STATUS_QUERY_CONFIRMATION:
        return "missing status-query confirmation"
    if enable_driver and enable_confirmation != ENABLED_STATUS_QUERY_CONFIRMATION:
        return "missing enabled-status-query confirmation"
    return None


def _frame_dicts(frames: tuple[CanFrame, ...] | list[CanFrame]) -> tuple[dict[str, object], ...]:
    return tuple({"can_id": f"0x{frame.can_id:x}", "data": frame.data.hex(), "extended": frame.extended} for frame in frames)


def _finish(audit_log: SafetyAuditLog | None, event: str, result: StatusQueryResult) -> StatusQueryResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={
                "transmitted_frames": list(result.transmitted_frames),
                "received_frames": list(result.received_frames),
                "duration_s": result.duration_s,
                "enable_driver": result.enable_driver,
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Guarded motor status/position query. Sends read frames only.")
    parser.add_argument("--duration", type=float, default=0.5)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {STATUS_QUERY_CONFIRMATION}")
    parser.add_argument("--enable-driver", action="store_true")
    parser.add_argument("--enable-confirm", default="", help=f"Required with --enable-driver: {ENABLED_STATUS_QUERY_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_status_query(
        duration_s=args.duration,
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        real_hardware_confirmation=args.confirm,
        enable_driver=args.enable_driver,
        enable_driver_confirmation=args.enable_confirm,
        audit_log=SafetyAuditLog(args.audit_log) if args.audit_log else None,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
