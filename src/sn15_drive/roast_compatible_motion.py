from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import sleep
from typing import Callable

from .canalyst_transport import CanalystTransport, CanalystTransportConfig
from .four_inch_canalyst import RpmCommand, encode_dual_velocity_frame, motor_disable_frame, motor_enable_sequence_frames
from .hardware_bringup import DRIVE_ARM_TOKEN
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog


ROAST_COMPAT_CONFIRMATION = "ROAST_COMPATIBLE_MOTION"
MAX_DISTANCE_M = 0.5
MAX_SPEED_MPS = 0.05
WHEEL_RADIUS_M = 0.0508


@dataclass(frozen=True)
class RoastCompatibleMotionResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    distance_m: float
    speed_mps: float
    duration_s: float
    wheel_radps: float
    left_rpm: int
    right_rpm: int
    frames: tuple[dict[str, object], ...]


def run_roast_compatible_motion(
    *,
    distance_m: float = 0.5,
    speed_mps: float = 0.05,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    transport_factory: Callable[[], CanalystTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    sleeper: Callable[[float], None] = sleep,
    audit_log: SafetyAuditLog | None = None,
) -> RoastCompatibleMotionResult:
    duration_s = abs(distance_m) / abs(speed_mps) if speed_mps else 0.0
    wheel_radps = speed_mps / WHEEL_RADIUS_M if speed_mps else 0.0
    left_rpm = int(wheel_radps * 60.0 / (2.0 * 3.141592653589793))
    right_rpm = -left_rpm
    frames = _sequence_frames(left_rpm, right_rpm)
    rejection = _validate(distance_m, speed_mps, real_hardware, arm_token, real_hardware_confirmation)
    if rejection is not None:
        return _finish(
            audit_log,
            "roast_compatible_motion_rejected",
            _result(False, rejection, real_hardware, False, distance_m, speed_mps, duration_s, wheel_radps, left_rpm, right_rpm, ()),
        )
    if not real_hardware:
        return _finish(
            audit_log,
            "roast_compatible_motion_dry_run",
            _result(
                True,
                "dry-run Roast-compatible sequence encoded; no hardware opened",
                False,
                False,
                distance_m,
                speed_mps,
                duration_s,
                wheel_radps,
                left_rpm,
                right_rpm,
                _frame_dicts(frames),
            ),
        )
    preflight_result = preflight()
    if not preflight_result.passed:
        return _finish(
            audit_log,
            "roast_compatible_motion_rejected",
            _result(False, f"drive preflight failed: {preflight_result.reason}", True, False, distance_m, speed_mps, duration_s, wheel_radps, left_rpm, right_rpm, ()),
        )

    transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig(flush_timeout_s=None))
    opened = False
    error_reason: str | None = None
    try:
        transport.open()
        opened = True
        for frame in motor_enable_sequence_frames():
            _send_repeated(transport, frame)
        _send_repeated(transport, encode_dual_velocity_frame(RpmCommand(0, 0)))
        _send_repeated(transport, encode_dual_velocity_frame(RpmCommand(left_rpm, right_rpm)))
        sleeper(duration_s)
        _send_repeated(transport, encode_dual_velocity_frame(RpmCommand(0, 0)))
        _send_repeated(transport, motor_disable_frame())
    except Exception as exc:
        error_reason = f"Roast-compatible motion failed: {type(exc).__name__}: {exc}"
    finally:
        if opened:
            try:
                transport.close()
            except Exception as exc:
                if error_reason is None:
                    error_reason = f"Roast-compatible close failed: {type(exc).__name__}: {exc}"

    if error_reason is not None:
        return _finish(
            audit_log,
            "roast_compatible_motion_failed",
            _result(False, error_reason, True, opened, distance_m, speed_mps, duration_s, wheel_radps, left_rpm, right_rpm, _frame_dicts(frames)),
        )
    return _finish(
        audit_log,
        "roast_compatible_motion_real_hardware",
        _result(True, "Roast-compatible motion sequence completed", True, True, distance_m, speed_mps, duration_s, wheel_radps, left_rpm, right_rpm, _frame_dicts(frames)),
    )


def _send_repeated(transport: CanalystTransport, frame, repeats: int = 4) -> None:
    for _ in range(repeats):
        transport.send_frame(frame)
        sleep(0.001)


def _sequence_frames(left_rpm: int, right_rpm: int):
    return motor_enable_sequence_frames() + (
        encode_dual_velocity_frame(RpmCommand(0, 0)),
        encode_dual_velocity_frame(RpmCommand(left_rpm, right_rpm)),
        encode_dual_velocity_frame(RpmCommand(0, 0)),
        motor_disable_frame(),
    )


def _validate(distance_m: float, speed_mps: float, real_hardware: bool, arm_token: str, confirmation: str) -> str | None:
    if distance_m <= 0 or distance_m > MAX_DISTANCE_M:
        return f"distance must be > 0 and <= {MAX_DISTANCE_M:.2f} m"
    if speed_mps <= 0 or speed_mps > MAX_SPEED_MPS:
        return f"speed must be > 0 and <= {MAX_SPEED_MPS:.2f} m/s"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and confirmation != ROAST_COMPAT_CONFIRMATION:
        return "missing Roast-compatible confirmation"
    return None


def _result(
    accepted: bool,
    reason: str,
    real_hardware: bool,
    opened_hardware: bool,
    distance_m: float,
    speed_mps: float,
    duration_s: float,
    wheel_radps: float,
    left_rpm: int,
    right_rpm: int,
    frames: tuple[dict[str, object], ...],
) -> RoastCompatibleMotionResult:
    return RoastCompatibleMotionResult(accepted, reason, real_hardware, opened_hardware, distance_m, speed_mps, duration_s, wheel_radps, left_rpm, right_rpm, frames)


def _frame_dicts(frames) -> tuple[dict[str, object], ...]:
    return tuple({"can_id": f"0x{frame.can_id:x}", "data": frame.data.hex(), "repeat_count": 4} for frame in frames)


def _finish(audit_log: SafetyAuditLog | None, event: str, result: RoastCompatibleMotionResult) -> RoastCompatibleMotionResult:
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
                "wheel_radps": result.wheel_radps,
                "left_rpm": result.left_rpm,
                "right_rpm": result.right_rpm,
                "frames": list(result.frames),
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Roast-compatible guarded direct motion command.")
    parser.add_argument("--distance", type=float, default=0.5)
    parser.add_argument("--speed", type=float, default=0.05)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {ROAST_COMPAT_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)
    result = run_roast_compatible_motion(
        distance_m=args.distance,
        speed_mps=args.speed,
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        real_hardware_confirmation=args.confirm,
        audit_log=SafetyAuditLog(args.audit_log) if args.audit_log else None,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
