from __future__ import annotations

from dataclasses import dataclass
from math import floor, isfinite, pi


@dataclass(frozen=True)
class ScanNormalizerConfig:
    target_count: int = 1102
    angle_min_rad: float = -pi
    angle_max_rad: float = pi
    range_min_m: float = 0.15
    range_max_m: float = 16.0

    def validate(self) -> None:
        if self.target_count < 2:
            raise ValueError("target_count must be at least 2")
        if self.angle_max_rad <= self.angle_min_rad:
            raise ValueError("angle_max_rad must be greater than angle_min_rad")
        if self.range_min_m < 0.0 or self.range_max_m <= self.range_min_m:
            raise ValueError("range_max_m must be greater than range_min_m")

    @property
    def angle_increment_rad(self) -> float:
        return (self.angle_max_rad - self.angle_min_rad) / float(self.target_count - 1)


@dataclass(frozen=True)
class ScanInput:
    ranges: tuple[float, ...]
    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float


@dataclass(frozen=True)
class ScanNormalizerStats:
    input_count: int
    finite_input_count: int
    finite_output_count: int


def normalize_scan(config: ScanNormalizerConfig, scan: ScanInput) -> tuple[tuple[float, ...], ScanNormalizerStats]:
    config.validate()
    if scan.angle_increment_rad <= 0.0:
        raise ValueError("scan angle_increment_rad must be positive")

    output = [float("inf")] * config.target_count
    finite_input_count = 0
    projected_count = 0
    target_increment = config.angle_increment_rad

    for index, raw_range in enumerate(scan.ranges):
        scan_range = float(raw_range)
        if not isfinite(scan_range):
            continue
        if scan_range < scan.range_min_m or scan_range > scan.range_max_m:
            continue
        if scan_range < config.range_min_m or scan_range > config.range_max_m:
            continue

        finite_input_count += 1
        angle = scan.angle_min_rad + float(index) * scan.angle_increment_rad
        if angle < config.angle_min_rad or angle > config.angle_max_rad:
            continue

        bin_index = int(floor((angle - config.angle_min_rad) / target_increment + 0.5))
        if 0 <= bin_index < config.target_count and scan_range < output[bin_index]:
            if not isfinite(output[bin_index]):
                projected_count += 1
            output[bin_index] = scan_range

    return (
        tuple(output),
        ScanNormalizerStats(
            input_count=len(scan.ranges),
            finite_input_count=finite_input_count,
            finite_output_count=projected_count,
        ),
    )
