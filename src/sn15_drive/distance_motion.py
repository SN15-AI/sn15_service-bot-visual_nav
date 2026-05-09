from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import sleep
from typing import Callable

from sn15_navigation.controller import VelocityCommand

from .canalyst_transport import CanalystTransport, CanalystTransportConfig
from .four_inch_canalyst import FakeCanFrameTransport, FourInchCanalystDriveBackend, send_motor_disable, send_motor_enable_sequence
from .hardware_bringup import DRIVE_ARM_TOKEN
from .interface import CommandEnvelope, DriveController, DriveSafetyConfig
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog
from .stage_gates import require_successful_stage


DISTANCE_MOTION_CONFIRMATION = "CANALYST_DISTANCE_MOTION"
ENABLE_DRIVER_CONFIRMATION = "CANALYST_ENABLE_DRIVER"
MAX_DISTANCE_M = 1.0
MAX_DISTANCE_SPEED_MPS = 0.05
MIN_DISTANCE_SPEED_MPS = 0.01


@dataclass(frozen=True)
class DistanceMotionResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    distance_m: float
    speed_mps: float
    duration_s: float
    enable_driver: bool
    frames: tuple[dict[str, str], ...]


def run_distance_motion(
    *,
    distance_m: float,
    speed_mps: float = MAX_DISTANCE_SPEED_MPS,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    enable_driver: bool = False,
    enable_driver_confirmation: str = "",
    transport_factory: Callable[[], CanalystTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    sleeper: Callable[[float], None] = sleep,
    audit_log: SafetyAuditLog | None = None,
) -> DistanceMotionResult:
    duration_s = abs(distance_m) / abs(speed_mps) if speed_mps else 0.0
    rejection = _validate(
        distance_m,
        speed_mps,
        real_hardware,
        arm_token,
        real_hardware_confirmation,
        enable_driver,
        enable_driver_confirmation,
    )
    if rejection is not None:
        return _finish(
            audit_log,
            "distance_motion_rejected",
            DistanceMotionResult(False, rejection, real_hardware, False, distance_m, speed_mps, duration_s, enable_driver, ()),
        )

    command = VelocityCommand(linear_mps=speed_mps if distance_m >= 0 else -speed_mps, angular_radps=0.0)

    if real_hardware:
        if audit_log is None:
            return DistanceMotionResult(
                False,
                "real hardware distance motion requires --audit-log",
                True,
                False,
                distance_m,
                speed_mps,
                duration_s,
                enable_driver,
                (),
            )
        gate = require_successful_stage(audit_log.path, "limited_motion_real_hardware")
        if not gate.passed:
            return _finish(
                audit_log,
                "distance_motion_rejected",
                DistanceMotionResult(
                    False,
                    f"stage gate failed: {gate.reason}",
                    True,
                    False,
                    distance_m,
                    speed_mps,
                    duration_s,
                    enable_driver,
                    (),
                ),
            )
        preflight_result = preflight()
        if not preflight_result.passed:
            return _finish(
                audit_log,
                "distance_motion_rejected",
                DistanceMotionResult(
                    False,
                    f"drive preflight failed: {preflight_result.reason}",
                    True,
                    False,
                    distance_m,
                    speed_mps,
                    duration_s,
                    enable_driver,
                    (),
                ),
            )
        transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig())
        opened = False
        error_reason: str | None = None
        try:
            transport.open()
            opened = True
            _execute_sequence(transport, command, duration_s, sleeper, enable_driver=enable_driver)
        except Exception as exc:
            error_reason = f"distance motion failed: {type(exc).__name__}: {exc}"
        finally:
            if opened:
                try:
                    transport.close()
                except Exception as exc:
                    if error_reason is None:
                        error_reason = f"distance motion close failed: {type(exc).__name__}: {exc}"
        if error_reason is not None:
            return _finish(
                audit_log,
                "distance_motion_failed",
                DistanceMotionResult(
                    False,
                    error_reason,
                    True,
                    opened,
                    distance_m,
                    speed_mps,
                    duration_s,
                    enable_driver,
                    (),
                ),
            )
        return _finish(
            audit_log,
            "distance_motion_real_hardware",
            DistanceMotionResult(
                True,
                "distance motion sequence sent: zero, command, zero",
                True,
                True,
                distance_m,
                speed_mps,
                duration_s,
                enable_driver,
                (),
            ),
        )

    transport = FakeCanFrameTransport()
    _execute_sequence(transport, command, duration_s, sleeper=lambda _: None, enable_driver=enable_driver)
    return _finish(
        audit_log,
        "distance_motion_dry_run",
        DistanceMotionResult(
            True,
            "dry-run distance motion sequence encoded; no hardware opened",
            False,
            False,
            distance_m,
            speed_mps,
            duration_s,
            enable_driver,
            _frame_dicts(transport.frames),
        ),
    )


def _execute_sequence(
    transport: object,
    command: VelocityCommand,
    duration_s: float,
    sleeper: Callable[[float], None],
    *,
    enable_driver: bool = False,
) -> None:
    backend = FourInchCanalystDriveBackend(transport)
    controller = DriveController(
        backend=backend,
        config=DriveSafetyConfig(
            max_linear_mps=MAX_DISTANCE_SPEED_MPS,
            max_angular_radps=0.0,
            command_timeout_s=0.25,
            watchdog_timeout_s=0.25,
            require_armed=True,
        ),
    )
    controller.arm(DRIVE_ARM_TOKEN)
    if enable_driver:
        send_motor_enable_sequence(transport)
    backend.stop()
    try:
        result = controller.submit(CommandEnvelope.now(command, source="distance_motion"))
        if not result.accepted:
            backend.stop()
            raise RuntimeError(result.reason)
        sleeper(duration_s)
        backend.stop()
    finally:
        if enable_driver:
            backend.stop()
            send_motor_disable(transport)


def _validate(
    distance_m: float,
    speed_mps: float,
    real_hardware: bool,
    arm_token: str,
    real_hardware_confirmation: str,
    enable_driver: bool,
    enable_driver_confirmation: str,
) -> str | None:
    if distance_m == 0:
        return "distance must be non-zero"
    if abs(distance_m) > MAX_DISTANCE_M:
        return f"distance must be <= {MAX_DISTANCE_M:.2f}m"
    if abs(speed_mps) < MIN_DISTANCE_SPEED_MPS or abs(speed_mps) > MAX_DISTANCE_SPEED_MPS:
        return f"speed magnitude must be between {MIN_DISTANCE_SPEED_MPS:.2f} and {MAX_DISTANCE_SPEED_MPS:.2f} m/s"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and real_hardware_confirmation != DISTANCE_MOTION_CONFIRMATION:
        return "missing real hardware confirmation"
    if enable_driver and enable_driver_confirmation != ENABLE_DRIVER_CONFIRMATION:
        return "missing enable-driver confirmation"
    return None


def _frame_dicts(frames: object) -> tuple[dict[str, str], ...]:
    return tuple({"can_id": f"0x{frame.can_id:x}", "data": frame.data.hex()} for frame in frames)


def _finish(audit_log: SafetyAuditLog | None, event: str, result: DistanceMotionResult) -> DistanceMotionResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={
                "distance_m": result.distance_m,
                "speed_mps": result.speed_mps,
                "duration_s": result.duration_s,
                "enable_driver": result.enable_driver,
                "frames": list(result.frames),
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Guarded open-loop straight-line distance motion.")
    parser.add_argument("--distance", type=float, required=True)
    parser.add_argument("--speed", type=float, default=MAX_DISTANCE_SPEED_MPS)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {DISTANCE_MOTION_CONFIRMATION}")
    parser.add_argument("--enable-driver", action="store_true")
    parser.add_argument("--enable-confirm", default="", help=f"Required with --enable-driver: {ENABLE_DRIVER_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_distance_motion(
        distance_m=args.distance,
        speed_mps=args.speed,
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
