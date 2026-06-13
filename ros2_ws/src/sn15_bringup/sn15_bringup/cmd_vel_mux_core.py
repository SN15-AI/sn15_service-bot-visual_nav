from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class CmdVelMuxConfig:
    source_timeout_s: float = 0.35
    min_active_linear_mps: float = 0.005
    min_active_angular_radps: float = 0.01

    def validate(self) -> None:
        if self.source_timeout_s <= 0.0:
            raise ValueError("source_timeout_s must be positive")
        if self.min_active_linear_mps < 0.0:
            raise ValueError("min_active_linear_mps must be non-negative")
        if self.min_active_angular_radps < 0.0:
            raise ValueError("min_active_angular_radps must be non-negative")


@dataclass(frozen=True)
class TimedTwist:
    linear_x_mps: float
    angular_z_radps: float
    stamp_s: float


@dataclass(frozen=True)
class SelectedTwist:
    source: str
    linear_x_mps: float
    angular_z_radps: float


def twist_is_active(command: TimedTwist | None, *, now_s: float, config: CmdVelMuxConfig) -> bool:
    config.validate()
    if command is None:
        return False
    if now_s - command.stamp_s > config.source_timeout_s:
        return False
    return abs(command.linear_x_mps) >= config.min_active_linear_mps or abs(command.angular_z_radps) >= config.min_active_angular_radps


def twist_is_fresh(command: TimedTwist | None, *, now_s: float, config: CmdVelMuxConfig) -> bool:
    config.validate()
    return command is not None and now_s - command.stamp_s <= config.source_timeout_s


def select_cmd_vel(
    *,
    manual: TimedTwist | None,
    recovery: TimedTwist | None,
    nav: TimedTwist | None,
    now_s: float,
    config: CmdVelMuxConfig,
) -> SelectedTwist:
    config.validate()
    if twist_is_active(manual, now_s=now_s, config=config):
        return SelectedTwist("manual", float(manual.linear_x_mps), float(manual.angular_z_radps))
    if twist_is_active(recovery, now_s=now_s, config=config):
        return SelectedTwist("recovery", float(recovery.linear_x_mps), float(recovery.angular_z_radps))
    if twist_is_fresh(nav, now_s=now_s, config=config):
        return SelectedTwist("nav", float(nav.linear_x_mps), float(nav.angular_z_radps))
    return SelectedTwist("zero", 0.0, 0.0)
