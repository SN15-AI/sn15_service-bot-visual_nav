from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic, time
from typing import Protocol

from sn15_navigation.controller import VelocityCommand
from sn15_navigation.geometry import clamp

from .interface_types import DriveCommandResult
from .journal import DriveJournal


@dataclass(frozen=True)
class DriveSafetyConfig:
    max_linear_mps: float = 0.45
    max_angular_radps: float = 1.0
    command_timeout_s: float = 0.25
    watchdog_timeout_s: float = 0.5
    require_armed: bool = True


@dataclass(frozen=True)
class CommandEnvelope:
    command: VelocityCommand
    created_monotonic_s: float
    source: str = "autonomy"

    @staticmethod
    def now(command: VelocityCommand, source: str = "autonomy") -> "CommandEnvelope":
        return CommandEnvelope(command=command, created_monotonic_s=monotonic(), source=source)


class DriveBackend(Protocol):
    name: str

    def send(self, command: VelocityCommand) -> None:
        ...

    def stop(self) -> None:
        ...


class NullDrive:
    """Drive backend that records intent but never actuates hardware."""

    name = "null"

    def __init__(self) -> None:
        self.commands: list[VelocityCommand] = []
        self.stop_count = 0

    def send(self, command: VelocityCommand) -> None:
        self.commands.append(command)

    def stop(self) -> None:
        self.stop_count += 1
        self.commands.append(VelocityCommand(0.0, 0.0))


class DriveController:
    def __init__(
        self,
        backend: DriveBackend | None = None,
        config: DriveSafetyConfig | None = None,
        journal: DriveJournal | None = None,
    ) -> None:
        self.backend = backend or NullDrive()
        self.config = config or DriveSafetyConfig()
        self.journal = journal
        self._armed = False
        self._estopped = False
        self._estop_reason = ""
        self._last_command_monotonic_s: float | None = None

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def estopped(self) -> bool:
        return self._estopped

    def arm(self, token: str) -> bool:
        if self._estopped:
            self._journal("arm_rejected", detail="drive is estopped")
            return False
        if token != "ARM_SN15_DRIVE":
            self._journal("arm_rejected", detail="invalid token")
            return False
        self._armed = True
        self._journal("armed")
        return True

    def disarm(self) -> None:
        self._armed = False
        self.stop()
        self._journal("disarmed")

    def trigger_estop(self, reason: str) -> DriveCommandResult:
        self._estopped = True
        self._estop_reason = reason
        self._armed = False
        self.stop()
        result = self._result(False, f"estop triggered: {reason}", VelocityCommand(0.0, 0.0))
        self._journal("estop_triggered", result, reason)
        return result

    def reset_estop(self, token: str) -> bool:
        if token != "RESET_SN15_ESTOP":
            self._journal("estop_reset_rejected", detail="invalid token")
            return False
        self._estopped = False
        self._estop_reason = ""
        self._journal("estop_reset")
        return True

    def submit(self, envelope: CommandEnvelope) -> DriveCommandResult:
        age_s = monotonic() - envelope.created_monotonic_s
        if self._estopped:
            self.stop()
            result = self._result(False, f"drive is estopped: {self._estop_reason}", VelocityCommand(0.0, 0.0))
            self._journal("command_rejected", result)
            return result
        if self.config.require_armed and not self._armed:
            self.stop()
            result = self._result(False, "drive is not armed", VelocityCommand(0.0, 0.0))
            self._journal("command_rejected", result)
            return result
        if age_s > self.config.command_timeout_s:
            self.stop()
            result = self._result(False, f"stale command: {age_s:.3f}s", VelocityCommand(0.0, 0.0))
            self._journal("command_rejected", result)
            return result

        limited = VelocityCommand(
            linear_mps=clamp(envelope.command.linear_mps, -self.config.max_linear_mps, self.config.max_linear_mps),
            angular_radps=clamp(
                envelope.command.angular_radps,
                -self.config.max_angular_radps,
                self.config.max_angular_radps,
            ),
        )
        self.backend.send(limited)
        self._last_command_monotonic_s = monotonic()
        result = self._result(True, "accepted", limited)
        self._journal("command_accepted", result)
        return result

    def watchdog_tick(self) -> DriveCommandResult:
        if self._last_command_monotonic_s is None:
            self.stop()
            result = self._result(False, "no command received", VelocityCommand(0.0, 0.0))
            self._journal("watchdog_stop", result)
            return result
        elapsed_s = monotonic() - self._last_command_monotonic_s
        if elapsed_s > self.config.watchdog_timeout_s:
            self.stop()
            result = self._result(False, f"watchdog timeout: {elapsed_s:.3f}s", VelocityCommand(0.0, 0.0))
            self._journal("watchdog_stop", result)
            return result
        result = self._result(True, "watchdog ok", VelocityCommand(0.0, 0.0))
        self._journal("watchdog_ok", result)
        return result

    def stop(self) -> None:
        self.backend.stop()
        self._last_command_monotonic_s = None

    def _result(self, accepted: bool, reason: str, command: VelocityCommand) -> DriveCommandResult:
        return DriveCommandResult(
            accepted=accepted,
            reason=reason,
            command_sent=command,
            backend=self.backend.name,
            armed=self._armed,
            estopped=self._estopped,
        )

    def _journal(self, event: str, result: DriveCommandResult | None = None, detail: str = "") -> None:
        if self.journal is not None:
            self.journal.record(event=event, result=result, detail=detail)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Exercise the safe SN15 drive interface.")
    parser.add_argument("--arm-token", default="")
    parser.add_argument("--estop", default="")
    parser.add_argument("--reset-estop-token", default="")
    parser.add_argument("--journal", type=Path)
    parser.add_argument("--linear", type=float, default=0.0)
    parser.add_argument("--angular", type=float, default=0.0)
    args = parser.parse_args(argv)

    controller = DriveController(journal=DriveJournal(args.journal) if args.journal else None)
    if args.estop:
        result = controller.trigger_estop(args.estop)
        print(json.dumps(asdict(result), indent=2, sort_keys=True))
        return 2
    if args.reset_estop_token:
        controller.reset_estop(args.reset_estop_token)
    if args.arm_token:
        controller.arm(args.arm_token)
    result = controller.submit(CommandEnvelope.now(VelocityCommand(args.linear, args.angular), source="cli"))
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
