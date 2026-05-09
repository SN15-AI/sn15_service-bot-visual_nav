from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import sleep
from typing import Callable

from sn15_navigation.controller import VelocityCommand

from .canalyst_transport import CanalystTransport, CanalystTransportConfig
from .four_inch_canalyst import FakeCanFrameTransport, FourInchCanalystDriveBackend
from .hardware_bringup import DRIVE_ARM_TOKEN
from .interface import CommandEnvelope, DriveController, DriveSafetyConfig
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog
from .stage_gates import require_successful_stage


LIMITED_MOTION_CONFIRMATION = "CANALYST_LIMITED_MOTION"
MAX_TEST_LINEAR_MPS = 0.08
MAX_TEST_ANGULAR_RADPS = 0.25
MAX_TEST_DURATION_S = 0.5


@dataclass(frozen=True)
class LimitedMotionResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    command: dict[str, float]
    duration_s: float
    frames: tuple[dict[str, str], ...]


def run_limited_motion(
    *,
    linear_mps: float,
    angular_radps: float,
    duration_s: float,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    transport_factory: Callable[[], CanalystTransport] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    sleeper: Callable[[float], None] = sleep,
    audit_log: SafetyAuditLog | None = None,
) -> LimitedMotionResult:
    rejection = _validate_request(
        linear_mps=linear_mps,
        angular_radps=angular_radps,
        duration_s=duration_s,
        real_hardware=real_hardware,
        arm_token=arm_token,
        real_hardware_confirmation=real_hardware_confirmation,
    )
    command = VelocityCommand(linear_mps, angular_radps)
    if rejection is not None:
        return _finish(
            audit_log,
            "limited_motion_rejected",
            LimitedMotionResult(
            accepted=False,
            reason=rejection,
            real_hardware=real_hardware,
            opened_hardware=False,
            command=asdict(command),
            duration_s=duration_s,
            frames=(),
            ),
        )

    if real_hardware:
        if audit_log is None:
            return _finish(
                None,
                "limited_motion_rejected",
                LimitedMotionResult(
                    accepted=False,
                    reason="real hardware limited motion requires --audit-log",
                    real_hardware=True,
                    opened_hardware=False,
                    command=asdict(command),
                    duration_s=duration_s,
                    frames=(),
                ),
            )
        gate = require_successful_stage(audit_log.path, "zero_bringup_real_hardware")
        if not gate.passed:
            return _finish(
                audit_log,
                "limited_motion_rejected",
                LimitedMotionResult(
                    accepted=False,
                    reason=f"stage gate failed: {gate.reason}",
                    real_hardware=True,
                    opened_hardware=False,
                    command=asdict(command),
                    duration_s=duration_s,
                    frames=(),
                ),
            )
        preflight_result = preflight()
        if not preflight_result.passed:
            return _finish(
                audit_log,
                "limited_motion_rejected",
                LimitedMotionResult(
                accepted=False,
                reason=f"drive preflight failed: {preflight_result.reason}",
                real_hardware=True,
                opened_hardware=False,
                command=asdict(command),
                duration_s=duration_s,
                frames=(),
                ),
            )
        transport = transport_factory() if transport_factory is not None else CanalystTransport(CanalystTransportConfig())
        opened = False
        try:
            transport.open()
            opened = True
            _execute_sequence(transport, command, duration_s, sleeper)
        finally:
            if opened:
                transport.close()
        return _finish(
            audit_log,
            "limited_motion_real_hardware",
            LimitedMotionResult(
            accepted=True,
            reason="limited motion sequence sent: zero, command, zero",
            real_hardware=True,
            opened_hardware=True,
            command=asdict(command),
            duration_s=duration_s,
            frames=(),
            ),
        )

    transport = FakeCanFrameTransport()
    _execute_sequence(transport, command, duration_s, sleeper=lambda _: None)
    return _finish(
        audit_log,
        "limited_motion_dry_run",
        LimitedMotionResult(
        accepted=True,
        reason="dry-run limited motion sequence encoded; no hardware opened",
        real_hardware=False,
        opened_hardware=False,
        command=asdict(command),
        duration_s=duration_s,
        frames=_frame_dicts(transport.frames),
        ),
    )


def _execute_sequence(transport: object, command: VelocityCommand, duration_s: float, sleeper: Callable[[float], None]) -> None:
    backend = FourInchCanalystDriveBackend(transport)
    controller = DriveController(
        backend=backend,
        config=DriveSafetyConfig(
            max_linear_mps=MAX_TEST_LINEAR_MPS,
            max_angular_radps=MAX_TEST_ANGULAR_RADPS,
            command_timeout_s=0.25,
            watchdog_timeout_s=0.25,
            require_armed=True,
        ),
    )
    controller.arm(DRIVE_ARM_TOKEN)
    backend.stop()
    result = controller.submit(CommandEnvelope.now(command, source="limited_motion_test"))
    if not result.accepted:
        backend.stop()
        raise RuntimeError(result.reason)
    sleeper(duration_s)
    backend.stop()


def _validate_request(
    *,
    linear_mps: float,
    angular_radps: float,
    duration_s: float,
    real_hardware: bool,
    arm_token: str,
    real_hardware_confirmation: str,
) -> str | None:
    if abs(linear_mps) > MAX_TEST_LINEAR_MPS:
        return f"linear command exceeds limited-motion cap {MAX_TEST_LINEAR_MPS:.2f} m/s"
    if abs(angular_radps) > MAX_TEST_ANGULAR_RADPS:
        return f"angular command exceeds limited-motion cap {MAX_TEST_ANGULAR_RADPS:.2f} rad/s"
    if duration_s <= 0 or duration_s > MAX_TEST_DURATION_S:
        return f"duration must be > 0 and <= {MAX_TEST_DURATION_S:.2f}s"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and real_hardware_confirmation != LIMITED_MOTION_CONFIRMATION:
        return "missing real hardware confirmation"
    return None


def _frame_dicts(frames: object) -> tuple[dict[str, str], ...]:
    return tuple({"can_id": f"0x{frame.can_id:x}", "data": frame.data.hex()} for frame in frames)


def _finish(audit_log: SafetyAuditLog | None, event: str, result: LimitedMotionResult) -> LimitedMotionResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={
                "command": result.command,
                "duration_s": result.duration_s,
                "frames": list(result.frames),
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Guarded four-inch CANalyst limited-motion test.")
    parser.add_argument("--linear", type=float, default=0.0)
    parser.add_argument("--angular", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=0.2)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {LIMITED_MOTION_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_limited_motion(
        linear_mps=args.linear,
        angular_radps=args.angular,
        duration_s=args.duration,
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        real_hardware_confirmation=args.confirm,
        audit_log=SafetyAuditLog(args.audit_log) if args.audit_log else None,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
