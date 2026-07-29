from __future__ import annotations

from dataclasses import dataclass
from math import atan2, isfinite, pi, sqrt
from time import monotonic
from typing import Protocol


VSLAM_SUCCESS = 1


class HeaderLike(Protocol):
    frame_id: str


class StampLike(Protocol):
    sec: int
    nanosec: int


@dataclass(frozen=True)
class VslamGateConfig:
    odom_frame: str = "odom"
    base_frame: str = "base_link"
    max_odom_age_s: float = 0.50
    min_quaternion_norm: float = 0.90
    max_quaternion_norm: float = 1.10
    require_success_status: bool = True
    required_consecutive_valid: int = 5
    max_valid_linear_speed_mps: float = 0.75
    max_valid_angular_speed_radps: float = 1.5
    max_valid_position_jump_m: float = 0.35
    max_absolute_position_m: float = 0.0
    max_distance_from_start_m: float = 0.0
    reseed_after_invalid_s: float = 2.0
    allow_automatic_reseed: bool = True

    def validate(self) -> None:
        if not self.odom_frame:
            raise ValueError("odom_frame must not be empty")
        if not self.base_frame:
            raise ValueError("base_frame must not be empty")
        if self.max_odom_age_s <= 0.0:
            raise ValueError("max_odom_age_s must be positive")
        if self.min_quaternion_norm <= 0.0:
            raise ValueError("min_quaternion_norm must be positive")
        if self.max_quaternion_norm < self.min_quaternion_norm:
            raise ValueError("max_quaternion_norm must be >= min_quaternion_norm")
        if self.required_consecutive_valid <= 0:
            raise ValueError("required_consecutive_valid must be positive")
        if self.max_valid_linear_speed_mps <= 0.0:
            raise ValueError("max_valid_linear_speed_mps must be positive")
        if self.max_valid_angular_speed_radps <= 0.0:
            raise ValueError("max_valid_angular_speed_radps must be positive")
        if self.max_valid_position_jump_m <= 0.0:
            raise ValueError("max_valid_position_jump_m must be positive")
        if self.max_absolute_position_m < 0.0:
            raise ValueError("max_absolute_position_m must be non-negative")
        if self.max_distance_from_start_m < 0.0:
            raise ValueError("max_distance_from_start_m must be non-negative")
        if self.reseed_after_invalid_s <= self.max_odom_age_s:
            raise ValueError("reseed_after_invalid_s must be greater than max_odom_age_s")


@dataclass(frozen=True)
class GateDecision:
    valid: bool
    ready: bool
    reason: str
    quaternion_norm: float
    consecutive_valid: int


def stamp_to_seconds(stamp: StampLike) -> float:
    return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0


def finite_odometry_fields(msg) -> bool:
    pose = msg.pose.pose
    twist = msg.twist.twist
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
        twist.linear.x,
        twist.linear.y,
        twist.linear.z,
        twist.angular.x,
        twist.angular.y,
        twist.angular.z,
    )
    return all(isfinite(float(value)) for value in values)


def quaternion_norm(q) -> float:
    return sqrt(float(q.x) * float(q.x) + float(q.y) * float(q.y) + float(q.z) * float(q.z) + float(q.w) * float(q.w))


class VslamGateState:
    def __init__(self, config: VslamGateConfig) -> None:
        config.validate()
        self.config = config
        self.last_status_state: int | None = None
        self.last_valid_wall_s: float | None = None
        self.last_valid_ros_s: float | None = None
        self.last_valid_x_m: float | None = None
        self.last_valid_y_m: float | None = None
        self.last_valid_yaw_rad: float | None = None
        self.start_x_m: float | None = None
        self.start_y_m: float | None = None
        self.consecutive_valid = 0

    def update_status(self, vo_state: int) -> None:
        self.last_status_state = int(vo_state)

    def evaluate(self, msg, now_ros_s: float, now_wall_s: float | None = None) -> GateDecision:
        now_wall_s = monotonic() if now_wall_s is None else now_wall_s
        if self.config.require_success_status and self.last_status_state != VSLAM_SUCCESS:
            self.consecutive_valid = 0
            return GateDecision(False, False, f"visual_slam status is not success: {self.last_status_state}", 0.0, 0)
        if msg.header.frame_id != self.config.odom_frame:
            self.consecutive_valid = 0
            return GateDecision(False, False, f"unexpected odom frame: {msg.header.frame_id}", 0.0, 0)
        if msg.child_frame_id != self.config.base_frame:
            self.consecutive_valid = 0
            return GateDecision(False, False, f"unexpected child frame: {msg.child_frame_id}", 0.0, 0)
        age_s = now_ros_s - stamp_to_seconds(msg.header.stamp)
        if age_s > self.config.max_odom_age_s:
            self.consecutive_valid = 0
            return GateDecision(False, False, f"odometry is stale: {age_s:.3f}s", 0.0, 0)
        if not finite_odometry_fields(msg):
            self.consecutive_valid = 0
            return GateDecision(False, False, "odometry contains non-finite pose or twist", 0.0, 0)
        q_norm = quaternion_norm(msg.pose.pose.orientation)
        if q_norm < self.config.min_quaternion_norm or q_norm > self.config.max_quaternion_norm:
            self.consecutive_valid = 0
            return GateDecision(False, False, f"quaternion norm out of range: {q_norm:.6f}", q_norm, 0)
        pose = msg.pose.pose
        x_m = float(pose.position.x)
        y_m = float(pose.position.y)
        yaw_rad = yaw_from_quaternion(pose.orientation)
        if self.config.max_absolute_position_m > 0.0:
            distance_from_origin_m = sqrt(x_m * x_m + y_m * y_m)
            if distance_from_origin_m > self.config.max_absolute_position_m:
                return self._reject_transient_outlier(
                    f"odometry absolute position implausible: {distance_from_origin_m:.3f}m",
                    q_norm,
                )
        if self.start_x_m is None or self.start_y_m is None:
            self.start_x_m = x_m
            self.start_y_m = y_m
        distance_from_start_m = sqrt((x_m - self.start_x_m) ** 2 + (y_m - self.start_y_m) ** 2)
        if self.config.max_distance_from_start_m > 0.0 and distance_from_start_m > self.config.max_distance_from_start_m:
            return self._reject_transient_outlier(
                f"odometry distance from start implausible: {distance_from_start_m:.3f}m",
                q_norm,
            )
        if self.last_valid_ros_s is not None:
            dt_s = stamp_to_seconds(msg.header.stamp) - self.last_valid_ros_s
            if dt_s <= 0.0:
                self.consecutive_valid = 0
                return GateDecision(False, False, f"odometry timestamp did not advance: {dt_s:.3f}s", q_norm, 0)
            dx_m = x_m - float(self.last_valid_x_m)
            dy_m = y_m - float(self.last_valid_y_m)
            distance_m = sqrt(dx_m * dx_m + dy_m * dy_m)
            yaw_delta_rad = abs(normalize_angle(yaw_rad - float(self.last_valid_yaw_rad)))
            linear_speed_mps = distance_m / dt_s
            angular_speed_radps = yaw_delta_rad / dt_s
            if distance_m > self.config.max_valid_position_jump_m:
                if self._last_valid_is_stale(now_wall_s):
                    if not self.config.allow_automatic_reseed:
                        return self._reject_transient_outlier(
                            f"odometry reset rejected; automatic reseed disabled: position jump was {distance_m:.3f}m",
                            q_norm,
                        )
                    return self._accept(
                        x_m,
                        y_m,
                        yaw_rad,
                        stamp_to_seconds(msg.header.stamp),
                        now_wall_s,
                        q_norm,
                        f"reseeded after odometry reset: position jump was {distance_m:.3f}m",
                    )
                return self._reject_transient_outlier(f"odometry position jump rejected: {distance_m:.3f}m", q_norm)
            if linear_speed_mps > self.config.max_valid_linear_speed_mps:
                return self._reject_transient_outlier(
                    f"odometry linear speed implausible: {linear_speed_mps:.3f}m/s", q_norm
                )
            if angular_speed_radps > self.config.max_valid_angular_speed_radps:
                return self._reject_transient_outlier(
                    f"odometry angular speed implausible: {angular_speed_radps:.3f}rad/s", q_norm
                )
        return self._accept(x_m, y_m, yaw_rad, stamp_to_seconds(msg.header.stamp), now_wall_s, q_norm, "valid")

    def _last_valid_is_stale(self, now_wall_s: float) -> bool:
        if self.last_valid_wall_s is None:
            return False
        return now_wall_s - self.last_valid_wall_s >= self.config.reseed_after_invalid_s

    def _accept(
        self,
        x_m: float,
        y_m: float,
        yaw_rad: float,
        stamp_s: float,
        now_wall_s: float,
        q_norm: float,
        reason: str,
    ) -> GateDecision:
        if reason.startswith("reseeded"):
            self.consecutive_valid = 0
        self.consecutive_valid += 1
        self.last_valid_wall_s = now_wall_s
        self.last_valid_ros_s = stamp_s
        self.last_valid_x_m = x_m
        self.last_valid_y_m = y_m
        self.last_valid_yaw_rad = yaw_rad
        ready = self.consecutive_valid >= self.config.required_consecutive_valid
        return GateDecision(True, ready, reason, q_norm, self.consecutive_valid)

    def _reject_transient_outlier(self, reason: str, q_norm: float) -> GateDecision:
        ready = self.consecutive_valid >= self.config.required_consecutive_valid
        return GateDecision(False, ready, reason, q_norm, self.consecutive_valid)


def yaw_from_quaternion(q) -> float:
    return atan2(
        2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y)),
        1.0 - 2.0 * (float(q.y) * float(q.y) + float(q.z) * float(q.z)),
    )


def normalize_angle(angle_rad: float) -> float:
    while angle_rad > pi:
        angle_rad -= 2.0 * pi
    while angle_rad < -pi:
        angle_rad += 2.0 * pi
    return angle_rad
