from __future__ import annotations

from dataclasses import dataclass
from math import atan2, ceil, hypot, inf, isfinite


@dataclass(frozen=True)
class OccupancyGridSpec:
    width: int
    height: int
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    frame_id: str
    data: tuple[int, ...]

    def validate(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("grid width and height must be positive")
        if self.resolution_m <= 0.0:
            raise ValueError("grid resolution_m must be positive")
        if len(self.data) != self.width * self.height:
            raise ValueError("grid data length must equal width * height")


@dataclass(frozen=True)
class LearnedFreespaceScanConfig:
    output_frame: str = "base_link"
    angle_min_rad: float = -1.20
    angle_max_rad: float = 1.20
    angle_increment_rad: float = 0.01
    range_min_m: float = 0.10
    range_max_m: float = 3.00
    occupied_threshold: int = 65
    unknown_is_obstacle: bool = False
    min_occupied_cells: int = 1
    min_free_cells: int = 20

    def validate(self) -> None:
        if self.angle_max_rad <= self.angle_min_rad:
            raise ValueError("angle_max_rad must be greater than angle_min_rad")
        if self.angle_increment_rad <= 0.0:
            raise ValueError("angle_increment_rad must be positive")
        if self.range_min_m <= 0.0 or self.range_max_m <= self.range_min_m:
            raise ValueError("range bounds must be positive and increasing")
        if not 0 <= self.occupied_threshold <= 100:
            raise ValueError("occupied_threshold must be in [0, 100]")
        if self.min_occupied_cells < 0:
            raise ValueError("min_occupied_cells must be non-negative")
        if self.min_free_cells < 0:
            raise ValueError("min_free_cells must be non-negative")


@dataclass(frozen=True)
class LearnedFreespaceScanResult:
    ranges: tuple[float, ...]
    free_cells: int
    occupied_cells: int
    unknown_cells: int
    used_occupied_cells: int
    valid: bool
    reason: str


def occupancy_grid_to_scan(
    grid: OccupancyGridSpec,
    config: LearnedFreespaceScanConfig,
) -> LearnedFreespaceScanResult:
    grid.validate()
    config.validate()

    free_cells = 0
    occupied_cells = 0
    unknown_cells = 0
    bin_count = _bin_count(config)
    ranges = [inf] * bin_count
    used_occupied_cells = 0

    for row in range(grid.height):
        y_m = grid.origin_y_m + (row + 0.5) * grid.resolution_m
        for col in range(grid.width):
            value = int(grid.data[row * grid.width + col])
            if value < 0:
                unknown_cells += 1
                occupied = config.unknown_is_obstacle
            elif value >= config.occupied_threshold:
                occupied_cells += 1
                occupied = True
            else:
                free_cells += 1
                occupied = False

            if not occupied:
                continue
            x_m = grid.origin_x_m + (col + 0.5) * grid.resolution_m
            distance_m = hypot(x_m, y_m)
            if not isfinite(distance_m) or distance_m < config.range_min_m or distance_m > config.range_max_m:
                continue
            angle_rad = atan2(y_m, x_m)
            if angle_rad < config.angle_min_rad or angle_rad > config.angle_max_rad:
                continue
            index = int((angle_rad - config.angle_min_rad) / config.angle_increment_rad)
            index = max(0, min(bin_count - 1, index))
            ranges[index] = min(ranges[index], distance_m)
            used_occupied_cells += 1

    valid = True
    reasons: list[str] = []
    if grid.frame_id != config.output_frame:
        valid = False
        reasons.append(f"grid frame {grid.frame_id!r} does not match output frame {config.output_frame!r}")
    if free_cells < config.min_free_cells:
        valid = False
        reasons.append(f"free cells {free_cells} below {config.min_free_cells}")
    if occupied_cells < config.min_occupied_cells:
        valid = False
        reasons.append(f"occupied cells {occupied_cells} below {config.min_occupied_cells}")

    return LearnedFreespaceScanResult(
        ranges=tuple(ranges),
        free_cells=free_cells,
        occupied_cells=occupied_cells,
        unknown_cells=unknown_cells,
        used_occupied_cells=used_occupied_cells,
        valid=valid,
        reason="ready" if valid else "; ".join(reasons),
    )


def _bin_count(config: LearnedFreespaceScanConfig) -> int:
    return int(ceil((config.angle_max_rad - config.angle_min_rad) / config.angle_increment_rad)) + 1
