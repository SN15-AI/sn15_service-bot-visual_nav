from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BlockedForwardRecoveryConfig:
    forward_trigger_mps: float = 0.015
    blocked_trigger_duration_s: float = 2.0
    backup_distance_m: float = 0.12
    backup_speed_mps: float = 0.055
    angular_speed_radps: float = 0.0
    command_duration_s: float = 0.0
    cooldown_s: float = 5.0
    clear_cancel_duration_s: float = 9.0
    source_timeout_s: float = 0.6
    left_sector_min_rad: float = 0.20
    left_sector_max_rad: float = 0.95
    right_sector_min_rad: float = -0.95
    right_sector_max_rad: float = -0.20

    def validate(self) -> None:
        if self.forward_trigger_mps <= 0.0:
            raise ValueError("forward_trigger_mps must be positive")
        if self.blocked_trigger_duration_s <= 0.0:
            raise ValueError("blocked_trigger_duration_s must be positive")
        if self.backup_distance_m <= 0.0:
            raise ValueError("backup_distance_m must be positive")
        if self.backup_speed_mps <= 0.0:
            raise ValueError("backup_speed_mps must be positive")
        if self.angular_speed_radps < 0.0:
            raise ValueError("angular_speed_radps must be non-negative")
        if self.command_duration_s < 0.0:
            raise ValueError("command_duration_s must be non-negative")
        if self.cooldown_s < 0.0:
            raise ValueError("cooldown_s must be non-negative")
        if self.clear_cancel_duration_s < 0.0:
            raise ValueError("clear_cancel_duration_s must be non-negative")
        if self.source_timeout_s <= 0.0:
            raise ValueError("source_timeout_s must be positive")
        if self.left_sector_max_rad <= self.left_sector_min_rad:
            raise ValueError("left sector bounds must be increasing")
        if self.right_sector_max_rad <= self.right_sector_min_rad:
            raise ValueError("right sector bounds must be increasing")

    @property
    def backup_duration_s(self) -> float:
        return self.backup_distance_m / self.backup_speed_mps

    @property
    def recovery_duration_s(self) -> float:
        return self.backup_duration_s + self.command_duration_s


@dataclass(frozen=True)
class RecoveryDecision:
    active: bool
    linear_x_mps: float
    angular_z_radps: float
    reason: str


def safety_state_blocks_forward(payload: dict[str, object]) -> bool:
    state = str(payload.get("state", ""))
    raw_linear = float(payload.get("raw_linear_x", 0.0) or 0.0)
    return raw_linear > 0.0 and state in {"directional_depth_blocked", "ultrasonic_blocked"}


def sector_min_range(
    ranges: tuple[float, ...],
    *,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    sector_min: float,
    sector_max: float,
) -> float | None:
    values: list[float] = []
    for index, raw in enumerate(ranges):
        if not math.isfinite(raw):
            continue
        value = float(raw)
        if value < range_min or value > range_max:
            continue
        angle = angle_min + index * angle_increment
        if sector_min <= angle <= sector_max:
            values.append(value)
    return min(values) if values else None


def choose_turn_direction(
    ranges: tuple[float, ...] | None,
    *,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    config: BlockedForwardRecoveryConfig,
) -> int:
    config.validate()
    if ranges is None:
        return 1
    left = sector_min_range(
        ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=range_min,
        range_max=range_max,
        sector_min=config.left_sector_min_rad,
        sector_max=config.left_sector_max_rad,
    )
    right = sector_min_range(
        ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=range_min,
        range_max=range_max,
        sector_min=config.right_sector_min_rad,
        sector_max=config.right_sector_max_rad,
    )
    if left is None and right is None:
        return 1
    if left is None:
        return 1
    if right is None:
        return -1
    return 1 if left >= right else -1


def recovery_decision(
    *,
    nav_linear_x_mps: float,
    nav_age_s: float,
    safety_blocked: bool,
    recovery_started_s: float,
    recovery_active_until_s: float,
    last_recovery_end_s: float,
    now_s: float,
    turn_direction: int,
    config: BlockedForwardRecoveryConfig,
    blocked_output_linear_x_mps: float | None = None,
    blocked_duration_s: float = 0.0,
) -> RecoveryDecision:
    config.validate()
    if now_s <= recovery_active_until_s:
        elapsed_s = max(0.0, now_s - recovery_started_s)
        if elapsed_s < config.backup_duration_s:
            return RecoveryDecision(True, -config.backup_speed_mps, 0.0, "active_backup")
        turn = 1 if turn_direction >= 0 else -1
        return RecoveryDecision(True, 0.0, turn * config.angular_speed_radps, "active_turn")
    if now_s - last_recovery_end_s < config.cooldown_s:
        return RecoveryDecision(False, 0.0, 0.0, "cooldown")
    if nav_age_s > config.source_timeout_s:
        return RecoveryDecision(False, 0.0, 0.0, "nav_stale")
    if nav_linear_x_mps < config.forward_trigger_mps:
        return RecoveryDecision(False, 0.0, 0.0, "nav_not_forward")
    output_blocked = (
        blocked_output_linear_x_mps is not None
        and abs(blocked_output_linear_x_mps) < config.forward_trigger_mps
    )
    if not safety_blocked and not output_blocked:
        return RecoveryDecision(False, 0.0, 0.0, "not_blocked")
    if blocked_duration_s < config.blocked_trigger_duration_s:
        return RecoveryDecision(False, 0.0, 0.0, "waiting_for_persistent_block")
    return RecoveryDecision(True, -config.backup_speed_mps, 0.0, "triggered")
