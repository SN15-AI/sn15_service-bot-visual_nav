from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from typing import Protocol

from sn15_navigation.controller import VelocityCommand

from .interface import CommandEnvelope, DriveController, DriveSafetyConfig


@dataclass(frozen=True)
class DifferentialDriveConfig:
    wheel_base_m: float = 0.46
    wheel_radius_m: float = 0.075
    max_wheel_radps: float = 12.0
    protocol_version: int = 1


@dataclass(frozen=True)
class WheelCommand:
    left_radps: float
    right_radps: float


class DriveTransport(Protocol):
    def write_line(self, line: str) -> str:
        ...


class FakeTransport:
    def __init__(self, response: str = "OK") -> None:
        self.response = response
        self.lines: list[str] = []

    def write_line(self, line: str) -> str:
        self.lines.append(line)
        return self.response


class DifferentialDriveBackend:
    name = "differential_fake_transport"

    def __init__(self, transport: DriveTransport, config: DifferentialDriveConfig | None = None) -> None:
        self.transport = transport
        self.config = config or DifferentialDriveConfig()

    def send(self, command: VelocityCommand) -> None:
        wheel_command = twist_to_wheels(command, self.config)
        line = serialize_wheel_command(wheel_command, self.config)
        response = self.transport.write_line(line)
        if response.strip() != "OK":
            raise RuntimeError(f"drive transport rejected command: {response}")

    def stop(self) -> None:
        response = self.transport.write_line(serialize_wheel_command(WheelCommand(0.0, 0.0), self.config))
        if response.strip() != "OK":
            raise RuntimeError(f"drive transport rejected stop: {response}")


def twist_to_wheels(command: VelocityCommand, config: DifferentialDriveConfig) -> WheelCommand:
    left_mps = command.linear_mps - command.angular_radps * config.wheel_base_m / 2.0
    right_mps = command.linear_mps + command.angular_radps * config.wheel_base_m / 2.0
    left_radps = left_mps / config.wheel_radius_m
    right_radps = right_mps / config.wheel_radius_m
    return WheelCommand(
        left_radps=_clamp(left_radps, -config.max_wheel_radps, config.max_wheel_radps),
        right_radps=_clamp(right_radps, -config.max_wheel_radps, config.max_wheel_radps),
    )


def serialize_wheel_command(command: WheelCommand, config: DifferentialDriveConfig) -> str:
    return f"SN15D v={config.protocol_version} left={command.left_radps:.4f} right={command.right_radps:.4f}"


def parse_wheel_command(line: str) -> WheelCommand:
    parts = dict(part.split("=", 1) for part in line.split() if "=" in part)
    return WheelCommand(left_radps=float(parts["left"]), right_radps=float(parts["right"]))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Exercise the fake differential drive backend.")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--linear", type=float, default=0.0)
    parser.add_argument("--angular", type=float, default=0.0)
    args = parser.parse_args(argv)

    transport = FakeTransport()
    backend = DifferentialDriveBackend(transport)
    controller = DriveController(backend=backend, config=DriveSafetyConfig())
    if args.arm_token:
        controller.arm(args.arm_token)
    result = controller.submit(CommandEnvelope.now(VelocityCommand(args.linear, args.angular), source="cli"))
    payload = {
        "result": asdict(result),
        "transport_lines": transport.lines,
    }
    print(json.dumps(payload, indent=2, sort_keys=True))
    return 0 if result.accepted else 2


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


if __name__ == "__main__":
    raise SystemExit(main())

