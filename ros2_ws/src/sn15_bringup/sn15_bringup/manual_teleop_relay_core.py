from __future__ import annotations

from dataclasses import dataclass
from time import monotonic


@dataclass(frozen=True)
class ManualTeleopConfig:
    linear_speed_mps: float = 0.05
    angular_speed_radps: float = 0.10
    command_timeout_s: float = 0.35
    latch_commands: bool = False

    def validate(self) -> None:
        if not 0.0 < self.linear_speed_mps <= 0.20:
            raise ValueError("linear_speed_mps must be in (0.0, 0.20]")
        if not 0.0 < self.angular_speed_radps <= 0.40:
            raise ValueError("angular_speed_radps must be in (0.0, 0.40]")
        if not 0.10 <= self.command_timeout_s <= 2.0:
            raise ValueError("command_timeout_s must be in [0.10, 2.0]")


@dataclass(frozen=True)
class TeleopCommand:
    linear_x_mps: float
    angular_z_radps: float
    active: bool
    label: str


class ManualTeleopState:
    def __init__(self, config: ManualTeleopConfig) -> None:
        config.validate()
        self.config = config
        self._linear_x_mps = 0.0
        self._angular_z_radps = 0.0
        self._last_command_s = 0.0
        self._label = "stopped"

    def command(self, label: str, now_s: float | None = None) -> TeleopCommand:
        now_s = monotonic() if now_s is None else now_s
        if label == "forward":
            self._linear_x_mps = self.config.linear_speed_mps
            self._angular_z_radps = 0.0
        elif label == "back":
            self._linear_x_mps = -self.config.linear_speed_mps
            self._angular_z_radps = 0.0
        elif label == "left":
            self._linear_x_mps = 0.0
            self._angular_z_radps = self.config.angular_speed_radps
        elif label == "right":
            self._linear_x_mps = 0.0
            self._angular_z_radps = -self.config.angular_speed_radps
        elif label == "stop":
            self._linear_x_mps = 0.0
            self._angular_z_radps = 0.0
        else:
            raise ValueError(f"unsupported teleop command: {label}")
        self._last_command_s = now_s
        self._label = label
        return self.current(now_s)

    def current(self, now_s: float | None = None) -> TeleopCommand:
        now_s = monotonic() if now_s is None else now_s
        active = self._label != "stop" and (
            self.config.latch_commands or (now_s - self._last_command_s) <= self.config.command_timeout_s
        )
        if not active:
            return TeleopCommand(0.0, 0.0, False, "stopped")
        return TeleopCommand(self._linear_x_mps, self._angular_z_radps, True, self._label)
