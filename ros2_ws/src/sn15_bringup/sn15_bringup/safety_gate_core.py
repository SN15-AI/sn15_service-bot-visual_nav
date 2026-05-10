from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class SafetyGateConfig:
    watchdog_timeout_s: float = 0.35
    zero_publish_period_s: float = 0.05
    state_publish_period_s: float = 1.0
    max_linear_mps: float = 0.12
    max_angular_radps: float = 0.25

    def validate(self) -> None:
        if self.watchdog_timeout_s <= 0.0:
            raise ValueError("watchdog_timeout_s must be positive")
        if self.zero_publish_period_s <= 0.0:
            raise ValueError("zero_publish_period_s must be positive")
        if self.state_publish_period_s <= 0.0:
            raise ValueError("state_publish_period_s must be positive")
        if self.max_linear_mps <= 0.0:
            raise ValueError("max_linear_mps must be positive")
        if self.max_angular_radps <= 0.0:
            raise ValueError("max_angular_radps must be positive")


def clamp_velocity(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))
