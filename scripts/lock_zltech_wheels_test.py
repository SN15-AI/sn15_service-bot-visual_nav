#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic, sleep

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = REPO_ROOT / "src"
if str(SRC_ROOT) not in sys.path:
    sys.path.insert(0, str(SRC_ROOT))

from sn15_drive.canalyst_transport import CanFrame, CanalystTransport, CanalystTransportConfig
from sn15_drive.four_inch_canalyst import RpmCommand, encode_dual_velocity_frame, motor_enable_sequence_frames
from sn15_drive.hardware_bringup import DRIVE_ARM_TOKEN


CONFIRMATION = "ZLTECH_LOCK_ZERO"
MAX_DURATION_S = 60.0


@dataclass(frozen=True)
class LockTestResult:
    accepted: bool
    reason: str
    real_hardware: bool
    opened_hardware: bool
    duration_s: float
    transmitted_frames: tuple[dict[str, object], ...]


def run_lock_test(
    *,
    duration_s: float,
    command_interval_s: float,
    real_hardware: bool,
    arm_token: str,
    confirmation: str,
    motor_can_id: int,
    device_index: int,
    channel: int,
    bitrate: int,
) -> LockTestResult:
    rejection = _validate(duration_s, command_interval_s, real_hardware, arm_token, confirmation)
    enable_frames = motor_enable_sequence_frames(motor_can_id)
    zero_frame = encode_dual_velocity_frame(RpmCommand(0, 0), motor_can_id)
    planned_frames = enable_frames + (zero_frame,)
    if rejection is not None:
        return LockTestResult(False, rejection, real_hardware, False, duration_s, ())

    if not real_hardware:
        return LockTestResult(
            True,
            "dry-run lock test encoded; no hardware opened",
            False,
            False,
            duration_s,
            _frame_dicts(planned_frames),
        )

    transport = CanalystTransport(
        CanalystTransportConfig(
            device_index=device_index,
            channel=channel,
            bitrate=bitrate,
            flush_timeout_s=1.0,
        )
    )
    transmitted: list[CanFrame] = []
    opened = False
    error_reason: str | None = None
    try:
        transport.open()
        opened = True
        for frame in enable_frames:
            _send_repeated(transport, frame, transmitted)
            sleep(0.001)

        deadline = monotonic() + duration_s
        while monotonic() < deadline:
            _send_repeated(transport, zero_frame, transmitted)
            sleep(command_interval_s)
    except Exception as exc:
        error_reason = f"lock test failed: {type(exc).__name__}: {exc}"
    finally:
        if opened:
            try:
                _send_repeated(transport, zero_frame, transmitted)
            finally:
                transport.close()

    if error_reason is not None:
        return LockTestResult(False, error_reason, True, opened, duration_s, _frame_dicts(tuple(transmitted)))
    return LockTestResult(
        True,
        "driver enabled and zero-RPM lock command held for requested duration",
        True,
        True,
        duration_s,
        _frame_dicts(tuple(transmitted)),
    )


def _send_repeated(transport: CanalystTransport, frame: CanFrame, transmitted: list[CanFrame], repeats: int = 4) -> None:
    for _ in range(repeats):
        transport.send_frame(frame)
        transmitted.append(frame)


def _validate(duration_s: float, command_interval_s: float, real_hardware: bool, arm_token: str, confirmation: str) -> str | None:
    if duration_s <= 0 or duration_s > MAX_DURATION_S:
        return f"duration must be > 0 and <= {MAX_DURATION_S:.1f}s"
    if command_interval_s <= 0 or command_interval_s > 1.0:
        return "command interval must be > 0 and <= 1.0s"
    if real_hardware and arm_token != DRIVE_ARM_TOKEN:
        return "invalid arm token"
    if real_hardware and confirmation != CONFIRMATION:
        return f"missing confirmation: {CONFIRMATION}"
    return None


def _frame_dicts(frames: tuple[CanFrame, ...]) -> tuple[dict[str, object], ...]:
    return tuple(
        {
            "can_id": f"0x{frame.can_id:x}",
            "data": frame.data.hex(),
            "extended": frame.extended,
            "remote": frame.remote,
        }
        for frame in frames
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Zero-RPM ZL Tech wheel lock test. No motion command is sent.")
    parser.add_argument("--duration", type=float, default=15.0, help=f"Hold lock duration in seconds, max {MAX_DURATION_S:.0f}.")
    parser.add_argument("--command-interval", type=float, default=0.1, help="Seconds between repeated zero-RPM commands.")
    parser.add_argument("--motor-can-id", type=lambda value: int(value, 0), default=0x601)
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument("--channel", type=int, default=0)
    parser.add_argument("--bitrate", type=int, default=500000)
    parser.add_argument("--real-hardware", action="store_true")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--confirm", default="", help=f"Required for real hardware: {CONFIRMATION}")
    args = parser.parse_args(argv)

    result = run_lock_test(
        duration_s=args.duration,
        command_interval_s=args.command_interval,
        real_hardware=args.real_hardware,
        arm_token=args.arm_token,
        confirmation=args.confirm,
        motor_can_id=args.motor_can_id,
        device_index=args.device_index,
        channel=args.channel,
        bitrate=args.bitrate,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
