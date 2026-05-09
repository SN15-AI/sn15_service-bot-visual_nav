from __future__ import annotations

from dataclasses import dataclass

from .controller import VelocityCommand
from .geometry import clamp


@dataclass(frozen=True)
class SafetyEnvelope:
    hard_stop_distance_m: float
    slow_distance_m: float

    def limit(self, command: VelocityCommand, nearest_obstacle_m: float | None) -> VelocityCommand:
        if nearest_obstacle_m is None:
            return VelocityCommand(0.0, 0.0)
        if nearest_obstacle_m <= self.hard_stop_distance_m:
            return VelocityCommand(0.0, 0.0)
        if nearest_obstacle_m >= self.slow_distance_m:
            return command

        span = self.slow_distance_m - self.hard_stop_distance_m
        scale = clamp((nearest_obstacle_m - self.hard_stop_distance_m) / span, 0.0, 1.0)
        return VelocityCommand(command.linear_mps * scale, command.angular_radps)

