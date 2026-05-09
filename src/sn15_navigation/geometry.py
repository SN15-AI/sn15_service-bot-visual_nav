from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, pi, sin


@dataclass(frozen=True)
class Point2D:
    x: float
    y: float

    def distance_to(self, other: "Point2D") -> float:
        return hypot(self.x - other.x, self.y - other.y)


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    @property
    def point(self) -> Point2D:
        return Point2D(self.x, self.y)

    def transform_point_to_base(self, point: Point2D) -> Point2D:
        dx = point.x - self.x
        dy = point.y - self.y
        c = cos(-self.yaw)
        s = sin(-self.yaw)
        return Point2D(c * dx - s * dy, s * dx + c * dy)

    def heading_to(self, point: Point2D) -> float:
        return atan2(point.y - self.y, point.x - self.x)


def normalize_angle(angle: float) -> float:
    while angle > pi:
        angle -= 2.0 * pi
    while angle < -pi:
        angle += 2.0 * pi
    return angle


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))

