from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Pose2D:
    timestamp_s: float
    x_m: float
    y_m: float
    yaw_rad: float
