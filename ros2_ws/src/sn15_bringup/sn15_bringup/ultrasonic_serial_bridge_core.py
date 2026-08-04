from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class UltrasonicSerialConfig:
    # The RP2040 firmware sends sensors in electrical order. On the current
    # robot, calibration showed serial column 1 is physical front-right and
    # serial column 3 is physical front-left.
    sensor_names: tuple[str, ...] = ("front_right", "front_center", "front_left")
    min_range_m: float = 0.03
    max_range_m: float = 4.0
    field_of_view_rad: float = 0.52

    def validate(self) -> None:
        if not self.sensor_names:
            raise ValueError("sensor_names must contain at least one sensor")
        if len(set(self.sensor_names)) != len(self.sensor_names):
            raise ValueError("sensor_names must be unique")
        for name in self.sensor_names:
            if not name:
                raise ValueError("sensor_names must not contain empty names")
        if self.min_range_m <= 0.0:
            raise ValueError("min_range_m must be positive")
        if self.max_range_m <= self.min_range_m:
            raise ValueError("max_range_m must be greater than min_range_m")
        if self.field_of_view_rad <= 0.0:
            raise ValueError("field_of_view_rad must be positive")


def parse_ultrasonic_csv_line(line: str, *, config: UltrasonicSerialConfig) -> tuple[float, ...] | None:
    config.validate()
    stripped = line.strip()
    if not stripped:
        return None
    parts = [part.strip() for part in stripped.split(",")]
    if len(parts) < len(config.sensor_names):
        return None
    values: list[float] = []
    for part in parts[: len(config.sensor_names)]:
        try:
            value = float(part)
        except ValueError:
            return None
        if not math.isfinite(value):
            return None
        values.append(value)
    return tuple(values)  # type: ignore[return-value]


def clamp_range_for_message(value_m: float, *, config: UltrasonicSerialConfig) -> float:
    config.validate()
    return max(config.min_range_m, min(config.max_range_m, float(value_m)))


def matches_stuck_all_sensors_default(
    values_m: tuple[float, ...],
    *,
    target_m: float,
    tolerance_m: float,
) -> bool:
    if target_m <= 0.0 or len(values_m) < 2:
        return False
    tolerance_m = max(0.0, float(tolerance_m))
    return all(abs(float(value_m) - target_m) <= tolerance_m for value_m in values_m)
