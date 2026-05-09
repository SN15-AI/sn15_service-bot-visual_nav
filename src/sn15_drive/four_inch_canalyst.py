from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from typing import Protocol

from sn15_navigation.controller import VelocityCommand

from .canalyst_transport import CanFrame
from .interface import CommandEnvelope, DriveController, DriveSafetyConfig


@dataclass(frozen=True)
class FourInchDriveConfig:
    wheel_base_m: float = 0.46
    wheel_radius_m: float = 0.0508
    max_wheel_rpm: int = 180
    motor_can_id: int = 0x601
    right_motor_inverted: bool = True
    can_frame_repeats: int = 4

    def __post_init__(self) -> None:
        if self.wheel_base_m <= 0:
            raise ValueError("wheel_base_m must be positive")
        if self.wheel_radius_m <= 0:
            raise ValueError("wheel_radius_m must be positive")
        if self.max_wheel_rpm <= 0:
            raise ValueError("max_wheel_rpm must be positive")
        if self.can_frame_repeats <= 0:
            raise ValueError("can_frame_repeats must be positive")


@dataclass(frozen=True)
class RpmCommand:
    left_rpm: int
    right_rpm: int


class CanFrameTransport(Protocol):
    def send_frame(self, frame: CanFrame) -> object:
        ...


class FourInchCanalystDriveBackend:
    name = "four_inch_canalyst"

    def __init__(self, transport: CanFrameTransport, config: FourInchDriveConfig | None = None) -> None:
        self.transport = transport
        self.config = config or FourInchDriveConfig()

    def send(self, command: VelocityCommand) -> None:
        rpm_command = twist_to_rpm(command, self.config)
        send_repeated_frame(
            self.transport,
            encode_dual_velocity_frame(rpm_command, self.config.motor_can_id),
            repeats=self.config.can_frame_repeats,
        )

    def stop(self) -> None:
        send_repeated_frame(
            self.transport,
            encode_dual_velocity_frame(RpmCommand(0, 0), self.config.motor_can_id),
            repeats=self.config.can_frame_repeats,
        )


class FakeCanFrameTransport:
    def __init__(self) -> None:
        self.frames: list[CanFrame] = []

    def send_frame(self, frame: CanFrame) -> None:
        self.frames.append(frame)


def twist_to_rpm(command: VelocityCommand, config: FourInchDriveConfig) -> RpmCommand:
    left_mps = command.linear_mps - command.angular_radps * config.wheel_base_m / 2.0
    right_mps = command.linear_mps + command.angular_radps * config.wheel_base_m / 2.0
    left_rpm = _mps_to_rpm(left_mps, config.wheel_radius_m)
    right_rpm = _mps_to_rpm(right_mps, config.wheel_radius_m)
    if config.right_motor_inverted:
        right_rpm = -right_rpm
    return RpmCommand(
        left_rpm=_clamp_int(left_rpm, -config.max_wheel_rpm, config.max_wheel_rpm),
        right_rpm=_clamp_int(right_rpm, -config.max_wheel_rpm, config.max_wheel_rpm),
    )


def encode_dual_velocity_frame(command: RpmCommand, motor_can_id: int = 0x601) -> CanFrame:
    payload = bytes((0x23, 0xFF, 0x60, 0x03)) + _int16_le(command.left_rpm) + _int16_le(command.right_rpm)
    return CanFrame(can_id=motor_can_id, data=payload, extended=False, remote=False)


def motor_enable_sequence_frames(motor_can_id: int = 0x601) -> tuple[CanFrame, ...]:
    payloads = (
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
    )
    return tuple(CanFrame(can_id=motor_can_id, data=payload) for payload in payloads)


def motor_disable_frame(motor_can_id: int = 0x601) -> CanFrame:
    return CanFrame(can_id=motor_can_id, data=bytes((0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00)))


def send_repeated_frame(transport: CanFrameTransport, frame: CanFrame, repeats: int = 4) -> None:
    if repeats <= 0:
        raise ValueError("repeats must be positive")
    for _ in range(repeats):
        transport.send_frame(frame)


def send_motor_enable_sequence(transport: CanFrameTransport, motor_can_id: int = 0x601, repeats: int = 4) -> None:
    for frame in motor_enable_sequence_frames(motor_can_id):
        send_repeated_frame(transport, frame, repeats=repeats)


def send_motor_disable(transport: CanFrameTransport, motor_can_id: int = 0x601, repeats: int = 4) -> None:
    send_repeated_frame(transport, motor_disable_frame(motor_can_id), repeats=repeats)


def _mps_to_rpm(linear_mps: float, wheel_radius_m: float) -> int:
    wheel_radps = linear_mps / wheel_radius_m
    return int(round(wheel_radps * 60.0 / (2.0 * math.pi)))


def _int16_le(value: int) -> bytes:
    if value < -32768 or value > 32767:
        raise ValueError("RPM value must fit in signed int16")
    return int(value).to_bytes(2, byteorder="little", signed=True)


def _clamp_int(value: int, lower: int, upper: int) -> int:
    return max(lower, min(upper, value))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Exercise the guarded four-inch CANalyst command encoder with a fake transport.")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--linear", type=float, default=0.0)
    parser.add_argument("--angular", type=float, default=0.0)
    args = parser.parse_args(argv)

    transport = FakeCanFrameTransport()
    backend = FourInchCanalystDriveBackend(transport)
    controller = DriveController(backend=backend, config=DriveSafetyConfig())
    if args.arm_token:
        controller.arm(args.arm_token)
    result = controller.submit(CommandEnvelope.now(VelocityCommand(args.linear, args.angular), source="cli"))
    payload = {
        "result": asdict(result),
        "frames": [{"can_id": f"0x{frame.can_id:x}", "data": frame.data.hex()} for frame in transport.frames],
    }
    print(json.dumps(payload, indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
