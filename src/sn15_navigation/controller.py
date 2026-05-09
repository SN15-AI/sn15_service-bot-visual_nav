from __future__ import annotations

from dataclasses import dataclass
from math import atan2

from .geometry import Point2D, Pose2D, clamp


@dataclass(frozen=True)
class VelocityCommand:
    linear_mps: float
    angular_radps: float


class PurePursuitController:
    def __init__(
        self,
        lookahead_m: float,
        max_linear_mps: float,
        max_angular_radps: float,
        goal_tolerance_m: float,
    ) -> None:
        if lookahead_m <= 0.0:
            raise ValueError("lookahead_m must be positive")
        self.lookahead_m = lookahead_m
        self.max_linear_mps = max_linear_mps
        self.max_angular_radps = max_angular_radps
        self.goal_tolerance_m = goal_tolerance_m

    def compute(self, pose: Pose2D, path: list[Point2D]) -> VelocityCommand:
        if not path:
            return VelocityCommand(0.0, 0.0)
        if pose.point.distance_to(path[-1]) <= self.goal_tolerance_m:
            return VelocityCommand(0.0, 0.0)

        target = self._select_lookahead(pose, path)
        target_base = pose.transform_point_to_base(target)
        angle_error = atan2(target_base.y, target_base.x)
        curvature = 2.0 * target_base.y / max(self.lookahead_m * self.lookahead_m, 1e-6)

        turn_scale = max(0.25, 1.0 - min(abs(angle_error), 1.2) / 1.2)
        linear = self.max_linear_mps * turn_scale
        angular = clamp(curvature * linear, -self.max_angular_radps, self.max_angular_radps)
        return VelocityCommand(linear, angular)

    def _select_lookahead(self, pose: Pose2D, path: list[Point2D]) -> Point2D:
        for point in path:
            if pose.point.distance_to(point) >= self.lookahead_m:
                return point
        return path[-1]

