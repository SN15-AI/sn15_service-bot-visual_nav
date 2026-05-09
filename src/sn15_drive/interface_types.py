from __future__ import annotations

from dataclasses import dataclass

from sn15_navigation.controller import VelocityCommand


@dataclass(frozen=True)
class DriveCommandResult:
    accepted: bool
    reason: str
    command_sent: VelocityCommand
    backend: str
    armed: bool
    estopped: bool = False

