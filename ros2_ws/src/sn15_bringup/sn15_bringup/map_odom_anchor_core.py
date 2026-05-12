from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Transform2D:
    x: float
    y: float
    yaw: float


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a: Transform2D, b: Transform2D) -> Transform2D:
    cos_yaw = math.cos(a.yaw)
    sin_yaw = math.sin(a.yaw)
    return Transform2D(
        x=a.x + cos_yaw * b.x - sin_yaw * b.y,
        y=a.y + sin_yaw * b.x + cos_yaw * b.y,
        yaw=normalize_angle(a.yaw + b.yaw),
    )


def inverse(transform: Transform2D) -> Transform2D:
    cos_yaw = math.cos(transform.yaw)
    sin_yaw = math.sin(transform.yaw)
    return Transform2D(
        x=-(cos_yaw * transform.x + sin_yaw * transform.y),
        y=sin_yaw * transform.x - cos_yaw * transform.y,
        yaw=normalize_angle(-transform.yaw),
    )


def map_to_odom_from_pose_estimate(map_base: Pose2D, odom_base: Pose2D) -> Transform2D:
    """Return T_map_odom = T_map_base * inverse(T_odom_base)."""

    return compose(
        Transform2D(map_base.x, map_base.y, map_base.yaw),
        inverse(Transform2D(odom_base.x, odom_base.y, odom_base.yaw)),
    )


def yaw_from_quaternion_z_w(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def quaternion_z_w_from_yaw(yaw: float) -> tuple[float, float]:
    return math.sin(0.5 * yaw), math.cos(0.5 * yaw)
