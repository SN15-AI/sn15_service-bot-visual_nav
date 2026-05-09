from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import sleep
from typing import Callable, Protocol

from .hardware_bringup import DRIVE_ARM_TOKEN
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import SafetyAuditLog


LEGACY_ROAST_CONFIRMATION = "ROAST_DIRECT_MOTOR_SMOKE"
MAX_DURATION_S = 2.0
MAX_RPM = 20


class LegacyDevice(Protocol):
    def send(self, channel: int, messages: object) -> object:
        ...

    def stop(self, channel: int) -> None:
        ...


@dataclass(frozen=True)
class LegacyRoastSmokeResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    left_rpm: int
    right_rpm: int
    duration_s: float
    transmitted_frames: tuple[dict[str, object], ...]


def run_legacy_roast_smoke(
    *,
    left_rpm: int = 10,
    right_rpm: int = -10,
    duration_s: float = 1.0,
    real_hardware: bool = False,
    arm_token: str = "",
    real_hardware_confirmation: str = "",
    device_factory: Callable[[], LegacyDevice] | None = None,
    message_factory: Callable[..., object] | None = None,
    preflight: Callable[[], DrivePreflightResult] = run_drive_preflight,
    sleeper: Callable[[float], None] = sleep,
    audit_log: SafetyAuditLog | None = None,
) -> LegacyRoastSmokeResult:
    rejection = _validate(left_rpm, right_rpm, duration_s, real_hardware, arm_token, real_hardware_confirmation)
    frames = _legacy_sequence(left_rpm, right_rpm)
    if rejection is not None:
        return _finish(
            audit_log,
            "legacy_roast_smoke_rejected",
            LegacyRoastSmokeResult(False, rejection, real_hardware, False, left_rpm, right_rpm, duration_s, ()),
        )

    if not real_hardware:
        return _finish(
            audit_log,
            "legacy_roast_smoke_dry_run",
            LegacyRoastSmokeResult(
                True,
                "dry-run legacy roast motor sequence encoded; no hardware opened",
                False,
                False,
                left_rpm,
                right_rpm,
                duration_s,
                _frame_dicts(frames),
            ),
        )

    preflight_result = preflight()
    if not preflight_result.passed:
        return _finish(
            audit_log,
            "legacy_roast_smoke_rejected",
            LegacyRoastSmokeResult(
                False,
                f"drive preflight failed: {preflight_result.reason}",
                True,
                False,
                left_rpm,
                right_rpm,
                duration_s,
                (),
            ),
        )

    opened = False
    error_reason: str | None = None
    try:
        device, message = _open_device(device_factory, message_factory)
        opened = True
        _send_payloads(device, message, frames.enable_payloads, channel=0)
        _send_payloads(device, message, (frames.zero_payload,), channel=0)
        _send_payloads(device, message, (frames.motion_payload,), channel=0)
        sleeper(duration_s)
        _send_payloads(device, message, (frames.zero_payload, frames.disable_payload), channel=0)
    except Exception as exc:
        error_reason = f"legacy roast smoke failed: {type(exc).__name__}: {exc}"
    finally:
        if opened:
            try:
                device.stop(0)
            except Exception as exc:
                if error_reason is None:
                    error_reason = f"legacy roast smoke stop failed: {type(exc).__name__}: {exc}"

    if error_reason is not None:
        return _finish(
            audit_log,
            "legacy_roast_smoke_failed",
            LegacyRoastSmokeResult(False, error_reason, True, opened, left_rpm, right_rpm, duration_s, _frame_dicts(frames)),
        )
    return _finish(
        audit_log,
        "legacy_roast_smoke_real_hardware",
        LegacyRoastSmokeResult(
            True,
            "legacy roast direct CANalyst sequence sent",
            True,
            True,
            left_rpm,
            right_rpm,
            duration_s,
            _frame_dicts(frames),
        ),
    )


@dataclass(frozen=True)
class LegacySequence:
    enable_payloads: tuple[bytes, ...]
    zero_payload: bytes
    motion_payload: bytes
    disable_payload: bytes


def _legacy_sequence(left_rpm: int, right_rpm: int) -> LegacySequence:
    return LegacySequence(
        enable_payloads=(
            bytes((0x2B, 0x0F, 0x20, 0x00, 0x01, 0x00, 0x00, 0x00)),
            bytes((0x2F, 0x60, 0x60, 0x00, 0x03, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x40, 0x60, 0x00, 0x07, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x83, 0x60, 0x01, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x83, 0x60, 0x02, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x84, 0x60, 0x01, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x84, 0x60, 0x02, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x40, 0x60, 0x00, 0x0F, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x05, 0x20, 0x00, 0x03, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x05, 0x20, 0x00, 0x03, 0x00, 0x00, 0x00)),
        ),
        zero_payload=bytes((0x23, 0xFF, 0x60, 0x03, 0x00, 0x00, 0x00, 0x00)),
        motion_payload=bytes((0x23, 0xFF, 0x60, 0x03)) + _int16_le(left_rpm) + _int16_le(right_rpm),
        disable_payload=bytes((0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00)),
    )


def _send_payloads(device: LegacyDevice, message_factory: Callable[..., object], payloads: tuple[bytes, ...], channel: int) -> None:
    for payload in payloads:
        msg = message_factory(can_id=0x601, remote=False, extended=False, data_len=8, data=tuple(payload))
        device.send(channel, [msg] * 4)
        sleep(0.001)


def _open_device(
    device_factory: Callable[[], LegacyDevice] | None,
    message_factory: Callable[..., object] | None,
) -> tuple[LegacyDevice, Callable[..., object]]:
    if device_factory is not None and message_factory is not None:
        return device_factory(), message_factory
    import canalystii

    return canalystii.CanalystDevice(bitrate=500000, timing0=None, timing1=None), canalystii.Message


def _validate(left_rpm: int, right_rpm: int, duration_s: float, real_hardware: bool, arm_token: str, confirmation: str) -> str | None:
    if abs(left_rpm) > MAX_RPM or abs(right_rpm) > MAX_RPM:
        return f"rpm magnitude must be <= {MAX_RPM}"
    if duration_s <= 0 or duration_s > MAX_DURATION_S:
        return f"duration must be > 0 and <= {MAX_DURATION_S:.1f}s"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and confirmation != LEGACY_ROAST_CONFIRMATION:
        return "missing legacy roast confirmation"
    return None


def _int16_le(value: int) -> bytes:
    return int(value).to_bytes(2, byteorder="little", signed=True)


def _frame_dicts(sequence: LegacySequence) -> tuple[dict[str, object], ...]:
    payloads = sequence.enable_payloads + (sequence.zero_payload, sequence.motion_payload, sequence.zero_payload, sequence.disable_payload)
    return tuple({"can_id": "0x601", "data": payload.hex(), "repeat_count": 4} for payload in payloads)


def _finish(audit_log: SafetyAuditLog | None, event: str, result: LegacyRoastSmokeResult) -> LegacyRoastSmokeResult:
    if audit_log is not None:
        audit_log.record(
            event=event,
            accepted=result.accepted,
            real_hardware=result.real_hardware,
            opened_hardware=result.opened_hardware,
            reason=result.reason,
            payload={
                "left_rpm": result.left_rpm,
                "right_rpm": result.right_rpm,
                "duration_s": result.duration_s,
                "transmitted_frames": list(result.transmitted_frames),
            },
        )
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Minimal direct CANalyst motor smoke based on the known Roast motor path.")
    parser.add_argument("--left-rpm", type=int, default=10)
    parser.add_argument("--right-rpm", type=int, default=-10)
    parser.add_argument("--duration", type=float, default=1.0)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {LEGACY_ROAST_CONFIRMATION}")
    parser.add_argument("--audit-log", type=Path)
    args = parser.parse_args(argv)

    result = run_legacy_roast_smoke(
        left_rpm=args.left_rpm,
        right_rpm=args.right_rpm,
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
