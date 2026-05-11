from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class SweepConfig:
    leg_distance_m: float = 0.5
    linear_mps: float = 0.05
    min_front_clearance_m: float = 0.70
    front_half_angle_rad: float = 0.35
    max_duration_s: float = 20.0

    def validate(self) -> None:
        if self.leg_distance_m <= 0.0 or self.leg_distance_m > 1.0:
            raise ValueError("leg_distance_m must be > 0 and <= 1.0")
        if self.linear_mps <= 0.0 or self.linear_mps > 0.10:
            raise ValueError("linear_mps must be > 0 and <= 0.10")
        if self.min_front_clearance_m <= 0.0:
            raise ValueError("min_front_clearance_m must be positive")
        if self.front_half_angle_rad <= 0.0 or self.front_half_angle_rad > math.pi / 2.0:
            raise ValueError("front_half_angle_rad must be in (0, pi/2]")
        if self.max_duration_s <= 0.0:
            raise ValueError("max_duration_s must be positive")


@dataclass(frozen=True)
class SweepState:
    started: bool = False
    finished: bool = False
    blocked: bool = False
    fault: str = ""
    start_x_m: float = 0.0
    start_y_m: float = 0.0
    distance_m: float = 0.0


def front_clearance_m(
    ranges: list[float] | tuple[float, ...],
    *,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    front_half_angle_rad: float,
) -> float | None:
    values: list[float] = []
    for index, value in enumerate(ranges):
        if not math.isfinite(value):
            continue
        if value < range_min or value > range_max:
            continue
        angle = angle_min + index * angle_increment
        if abs(angle) <= front_half_angle_rad:
            values.append(float(value))
    if not values:
        return None
    return min(values)


def update_forward_sweep(
    state: SweepState,
    *,
    x_m: float,
    y_m: float,
    clearance_m: float | None,
    elapsed_s: float,
    config: SweepConfig,
) -> tuple[SweepState, float, str]:
    config.validate()
    if state.finished or state.blocked or state.fault:
        return state, 0.0, "done"
    if clearance_m is not None and clearance_m < config.min_front_clearance_m:
        return SweepState(**{**state.__dict__, "blocked": True, "fault": f"front clearance {clearance_m:.2f}m below {config.min_front_clearance_m:.2f}m"}), 0.0, "blocked"
    if elapsed_s > config.max_duration_s:
        return SweepState(**{**state.__dict__, "fault": f"max duration {config.max_duration_s:.1f}s exceeded"}), 0.0, "timeout"
    if not state.started:
        state = SweepState(started=True, start_x_m=x_m, start_y_m=y_m)
    distance_m = math.hypot(x_m - state.start_x_m, y_m - state.start_y_m)
    if distance_m >= config.leg_distance_m:
        return SweepState(**{**state.__dict__, "finished": True, "distance_m": distance_m}), 0.0, "reached"
    return SweepState(**{**state.__dict__, "distance_m": distance_m}), config.linear_mps, "moving"
