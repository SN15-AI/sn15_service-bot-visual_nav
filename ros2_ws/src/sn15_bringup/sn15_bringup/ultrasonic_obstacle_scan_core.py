from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, floor, isfinite, pi, sin, sqrt


@dataclass(frozen=True)
class UltrasonicObstacleScanConfig:
    angle_min_rad: float = -pi
    angle_max_rad: float = pi
    angle_increment_rad: float = 0.02
    range_min_m: float = 0.03
    range_max_m: float = 2.05
    stale_timeout_s: float = 0.45
    front_mark_distance_m: float = 2.00
    rear_mark_distance_m: float = 2.00
    side_mark_distance_m: float = 2.00
    clear_range_m: float = 2.05
    project_clear_readings: bool = False
    mark_half_width_rad: float = 0.08

    def validate(self) -> None:
        if self.angle_increment_rad <= 0.0:
            raise ValueError("angle_increment_rad must be positive")
        if self.angle_max_rad <= self.angle_min_rad:
            raise ValueError("angle_max_rad must be greater than angle_min_rad")
        if self.range_min_m <= 0.0 or self.range_max_m <= self.range_min_m:
            raise ValueError("range bounds must be positive and increasing")
        if self.stale_timeout_s <= 0.0:
            raise ValueError("stale_timeout_s must be positive")
        if self.front_mark_distance_m <= 0.0:
            raise ValueError("front_mark_distance_m must be positive")
        if self.rear_mark_distance_m <= 0.0:
            raise ValueError("rear_mark_distance_m must be positive")
        if self.side_mark_distance_m <= 0.0:
            raise ValueError("side_mark_distance_m must be positive")
        if self.clear_range_m <= 0.0 or self.clear_range_m > self.range_max_m:
            raise ValueError("clear_range_m must be positive and <= range_max_m")
        if self.mark_half_width_rad < 0.0:
            raise ValueError("mark_half_width_rad must be non-negative")

    @property
    def bin_count(self) -> int:
        return int(floor((self.angle_max_rad - self.angle_min_rad) / self.angle_increment_rad)) + 1


@dataclass(frozen=True)
class UltrasonicSensorPose:
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class UltrasonicObstacleReading:
    name: str
    range_m: float
    min_range_m: float
    max_range_m: float
    age_s: float


@dataclass(frozen=True)
class UltrasonicObstacleScanStats:
    fresh: int
    stale: int
    marked: int
    clearing: int
    finite_bins: int
    marked_sensors: tuple[str, ...]


DEFAULT_ULTRASONIC_SENSOR_POSES: dict[str, UltrasonicSensorPose] = {
    "front_left": UltrasonicSensorPose(0.175, 0.14, 0.0),
    "front_center": UltrasonicSensorPose(0.175, 0.0, 0.0),
    "front_right": UltrasonicSensorPose(0.175, -0.14, 0.0),
    "left": UltrasonicSensorPose(-0.04, 0.24, 1.5708),
    "back_left": UltrasonicSensorPose(-0.25, 0.18, 2.3562),
    "middle_back": UltrasonicSensorPose(-0.34, 0.0, 3.1416),
    "back_right": UltrasonicSensorPose(-0.25, -0.18, -2.3562),
    "right": UltrasonicSensorPose(-0.04, -0.24, -1.5708),
}


def ultrasonic_mark_distance(sensor_name: str, *, config: UltrasonicObstacleScanConfig) -> float:
    normalized = sensor_name.lower()
    if "front" in normalized:
        return config.front_mark_distance_m
    if "back" in normalized or "rear" in normalized or normalized == "middle_back":
        return config.rear_mark_distance_m
    return config.side_mark_distance_m


def ultrasonic_obstacle_scan_ranges(
    readings: tuple[UltrasonicObstacleReading, ...] | list[UltrasonicObstacleReading],
    *,
    sensor_poses: dict[str, UltrasonicSensorPose],
    config: UltrasonicObstacleScanConfig,
) -> tuple[tuple[float, ...], UltrasonicObstacleScanStats]:
    config.validate()
    bins = [float("inf")] * config.bin_count
    fresh = 0
    stale = 0
    marked = 0
    clearing = 0
    marked_sensors: list[str] = []
    for reading in readings:
        pose = sensor_poses.get(reading.name)
        if pose is None:
            continue
        if reading.age_s > config.stale_timeout_s:
            stale += 1
            continue
        if not isfinite(reading.range_m):
            continue
        if reading.range_m < reading.min_range_m or reading.range_m > reading.max_range_m:
            continue
        fresh += 1
        mark_distance_m = ultrasonic_mark_distance(reading.name, config=config)
        if reading.range_m <= mark_distance_m:
            marked += _project_wedge(bins, range_m=reading.range_m, pose=pose, config=config)
            marked_sensors.append(reading.name)
        elif config.project_clear_readings:
            clearing += _project_wedge(bins, range_m=config.clear_range_m, pose=pose, config=config)
    finite_bins = sum(1 for value in bins if isfinite(value))
    return (
        tuple(bins),
        UltrasonicObstacleScanStats(
            fresh=fresh,
            stale=stale,
            marked=len(marked_sensors),
            clearing=clearing,
            finite_bins=finite_bins,
            marked_sensors=tuple(sorted(marked_sensors)),
        ),
    )


def _project_wedge(
    bins: list[float],
    *,
    range_m: float,
    pose: UltrasonicSensorPose,
    config: UltrasonicObstacleScanConfig,
) -> int:
    projected = 0
    half_steps = max(0, int(round(config.mark_half_width_rad / config.angle_increment_rad)))
    center_x = pose.x_m + range_m * cos(pose.yaw_rad)
    center_y = pose.y_m + range_m * sin(pose.yaw_rad)
    center_angle = atan2(center_y, center_x)
    center_index = int(round((center_angle - config.angle_min_rad) / config.angle_increment_rad))
    base_range = sqrt(center_x * center_x + center_y * center_y)
    if base_range < config.range_min_m or base_range > config.range_max_m:
        return 0
    for bin_index in range(center_index - half_steps, center_index + half_steps + 1):
        if bin_index < 0 or bin_index >= len(bins):
            continue
        angle = config.angle_min_rad + bin_index * config.angle_increment_rad
        if angle < config.angle_min_rad or angle > config.angle_max_rad:
            continue
        if base_range < bins[bin_index]:
            bins[bin_index] = base_range
            projected += 1
    return projected
