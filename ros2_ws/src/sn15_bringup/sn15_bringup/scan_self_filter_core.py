from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class ScanSelfFilterConfig:
    sensor_x_m: float = 0.205
    sensor_y_m: float = 0.0
    sensor_yaw_rad: float = 3.19
    mask_front_m: float = 0.25
    mask_rear_m: float = 0.12
    mask_half_width_m: float = 0.48

    def validate(self) -> None:
        if self.mask_front_m < 0.0 or self.mask_rear_m < 0.0 or self.mask_half_width_m < 0.0:
            raise ValueError("mask distances must be non-negative")


@dataclass(frozen=True)
class ScanSelfFilterStats:
    input_count: int
    finite_input_count: int
    masked_count: int
    finite_output_count: int


def filter_self_scan(
    ranges: Sequence[float],
    *,
    angle_min_rad: float,
    angle_increment_rad: float,
    config: ScanSelfFilterConfig,
) -> tuple[list[float], ScanSelfFilterStats]:
    config.validate()

    cos_yaw = math.cos(config.sensor_yaw_rad)
    sin_yaw = math.sin(config.sensor_yaw_rad)
    output = list(float(value) for value in ranges)
    finite_input_count = 0
    masked_count = 0

    for index, value in enumerate(output):
        if not math.isfinite(value) or value <= 0.0:
            continue
        finite_input_count += 1

        angle = angle_min_rad + float(index) * angle_increment_rad
        laser_x = value * math.cos(angle)
        laser_y = value * math.sin(angle)
        base_x = config.sensor_x_m + cos_yaw * laser_x - sin_yaw * laser_y
        base_y = config.sensor_y_m + sin_yaw * laser_x + cos_yaw * laser_y

        inside_mask = (
            -config.mask_rear_m <= base_x <= config.mask_front_m
            and abs(base_y) <= config.mask_half_width_m
        )
        if inside_mask:
            output[index] = math.inf
            masked_count += 1

    finite_output_count = sum(1 for value in output if math.isfinite(value) and value > 0.0)
    return output, ScanSelfFilterStats(
        input_count=len(ranges),
        finite_input_count=finite_input_count,
        masked_count=masked_count,
        finite_output_count=finite_output_count,
    )
