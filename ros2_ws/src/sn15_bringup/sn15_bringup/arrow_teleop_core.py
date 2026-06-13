from __future__ import annotations

from dataclasses import dataclass


ARROW_UP = "\x1b[A"
ARROW_DOWN = "\x1b[B"
ARROW_RIGHT = "\x1b[C"
ARROW_LEFT = "\x1b[D"
ALT_ARROW_UP = "\x1bOA"
ALT_ARROW_DOWN = "\x1bOB"
ALT_ARROW_RIGHT = "\x1bOC"
ALT_ARROW_LEFT = "\x1bOD"


@dataclass(frozen=True)
class ArrowTeleopConfig:
    linear_speed_mps: float = 0.05
    angular_speed_radps: float = 0.12
    hold_s: float = 0.35

    def validate(self) -> None:
        if not 0.0 < self.linear_speed_mps <= 0.20:
            raise ValueError("linear_speed_mps must be in (0.0, 0.20]")
        if not 0.0 < self.angular_speed_radps <= 0.40:
            raise ValueError("angular_speed_radps must be in (0.0, 0.40]")
        if not 0.05 <= self.hold_s <= 3600.0:
            raise ValueError("hold_s must be in [0.05, 3600.0]")


@dataclass(frozen=True)
class ArrowTeleopCommand:
    linear_x_mps: float
    angular_z_radps: float
    label: str
    quit: bool = False


def command_for_key(key: str, config: ArrowTeleopConfig) -> ArrowTeleopCommand | None:
    config.validate()
    if key in (ARROW_UP, ALT_ARROW_UP, "w", "W"):
        return ArrowTeleopCommand(config.linear_speed_mps, 0.0, "forward")
    if key in (ARROW_DOWN, ALT_ARROW_DOWN, "s", "S"):
        return ArrowTeleopCommand(-config.linear_speed_mps, 0.0, "back")
    if key in (ARROW_LEFT, ALT_ARROW_LEFT, "a", "A"):
        return ArrowTeleopCommand(0.0, config.angular_speed_radps, "left")
    if key in (ARROW_RIGHT, ALT_ARROW_RIGHT, "d", "D"):
        return ArrowTeleopCommand(0.0, -config.angular_speed_radps, "right")
    if key in (" ", "k", "K"):
        return ArrowTeleopCommand(0.0, 0.0, "stop")
    if key in ("q", "Q", "\x03"):
        return ArrowTeleopCommand(0.0, 0.0, "quit", quit=True)
    return None
