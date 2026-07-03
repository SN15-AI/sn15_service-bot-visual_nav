from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, floor, isfinite, pi, sin, sqrt


@dataclass(frozen=True)
class ScanMergerConfig:
    angle_min_rad: float = -pi
    angle_max_rad: float = pi
    angle_increment_rad: float = 0.01
    range_min_m: float = 0.12
    range_max_m: float = 6.0
    rplidar_x_m: float = 0.34
    rplidar_y_m: float = 0.0
    rplidar_yaw_rad: float = 3.19

    def validate(self) -> None:
        if self.angle_increment_rad <= 0.0:
            raise ValueError("angle_increment_rad must be positive")
        if self.angle_max_rad <= self.angle_min_rad:
            raise ValueError("angle_max_rad must be greater than angle_min_rad")
        if self.range_min_m < 0.0 or self.range_max_m <= self.range_min_m:
            raise ValueError("range_max_m must be greater than range_min_m")

    @property
    def bin_count(self) -> int:
        return int(floor((self.angle_max_rad - self.angle_min_rad) / self.angle_increment_rad)) + 1


@dataclass(frozen=True)
class ScanSpec:
    ranges: tuple[float, ...]
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float


@dataclass(frozen=True)
class MergeStats:
    projected: int
    finite_bins: int


def merge_scans(
    *,
    config: ScanMergerConfig,
    rplidar: ScanSpec | None,
    depth: ScanSpec | None,
) -> tuple[tuple[float, ...], MergeStats]:
    config.validate()
    bins = [float("inf")] * config.bin_count
    projected = 0
    if rplidar is not None:
        projected += _project_scan(
            bins,
            source=rplidar,
            config=config,
            x_offset_m=config.rplidar_x_m,
            y_offset_m=config.rplidar_y_m,
            yaw_rad=config.rplidar_yaw_rad,
        )
    if depth is not None:
        projected += _project_scan(
            bins,
            source=depth,
            config=config,
            x_offset_m=0.0,
            y_offset_m=0.0,
            yaw_rad=0.0,
        )
    finite_bins = sum(1 for value in bins if isfinite(value))
    return tuple(bins), MergeStats(projected=projected, finite_bins=finite_bins)


def _project_scan(
    bins: list[float],
    *,
    source: ScanSpec,
    config: ScanMergerConfig,
    x_offset_m: float,
    y_offset_m: float,
    yaw_rad: float,
) -> int:
    projected = 0
    yaw_cos = cos(yaw_rad)
    yaw_sin = sin(yaw_rad)
    for index, raw_range in enumerate(source.ranges):
        scan_range = float(raw_range)
        if not isfinite(scan_range):
            continue
        if scan_range < source.range_min_m or scan_range > source.range_max_m:
            continue
        source_angle = source.angle_min_rad + index * source.angle_increment_rad
        source_x = scan_range * cos(source_angle)
        source_y = scan_range * sin(source_angle)
        base_x = x_offset_m + yaw_cos * source_x - yaw_sin * source_y
        base_y = y_offset_m + yaw_sin * source_x + yaw_cos * source_y
        base_range = sqrt(base_x * base_x + base_y * base_y)
        if base_range < config.range_min_m or base_range > config.range_max_m:
            continue
        base_angle = atan2(base_y, base_x)
        if base_angle < config.angle_min_rad or base_angle > config.angle_max_rad:
            continue
        bin_index = int(round((base_angle - config.angle_min_rad) / config.angle_increment_rad))
        if 0 <= bin_index < len(bins) and base_range < bins[bin_index]:
            bins[bin_index] = base_range
            projected += 1
    return projected
