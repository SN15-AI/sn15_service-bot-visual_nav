from __future__ import annotations

from dataclasses import dataclass
from math import floor


UNKNOWN = -1


@dataclass(frozen=True)
class GridSpec:
    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float


@dataclass(frozen=True)
class AccumulatedGrid:
    spec: GridSpec
    data: tuple[int, ...]


def merge_occupancy_grid(
    accumulated: AccumulatedGrid | None,
    incoming_spec: GridSpec,
    incoming_data: tuple[int, ...],
    *,
    occupied_threshold: int = 50,
) -> AccumulatedGrid:
    if incoming_spec.width <= 0 or incoming_spec.height <= 0:
        raise ValueError("incoming grid dimensions must be positive")
    if incoming_spec.resolution <= 0.0:
        raise ValueError("incoming grid resolution must be positive")
    if len(incoming_data) != incoming_spec.width * incoming_spec.height:
        raise ValueError("incoming data length does not match grid dimensions")

    if accumulated is None:
        return AccumulatedGrid(incoming_spec, tuple(int(v) for v in incoming_data))

    if abs(accumulated.spec.resolution - incoming_spec.resolution) > 1e-6:
        raise ValueError(
            f"resolution changed from {accumulated.spec.resolution:.6f} to {incoming_spec.resolution:.6f}"
        )

    resolution = accumulated.spec.resolution
    min_x = min(accumulated.spec.origin_x, incoming_spec.origin_x)
    min_y = min(accumulated.spec.origin_y, incoming_spec.origin_y)
    max_x = max(
        accumulated.spec.origin_x + accumulated.spec.width * resolution,
        incoming_spec.origin_x + incoming_spec.width * resolution,
    )
    max_y = max(
        accumulated.spec.origin_y + accumulated.spec.height * resolution,
        incoming_spec.origin_y + incoming_spec.height * resolution,
    )

    width = int(round((max_x - min_x) / resolution))
    height = int(round((max_y - min_y) / resolution))
    merged = [UNKNOWN] * (width * height)

    _copy_into(merged, GridSpec(resolution, width, height, min_x, min_y), accumulated.spec, accumulated.data)
    _copy_into(
        merged,
        GridSpec(resolution, width, height, min_x, min_y),
        incoming_spec,
        incoming_data,
        occupied_threshold=occupied_threshold,
    )

    return AccumulatedGrid(GridSpec(resolution, width, height, min_x, min_y), tuple(merged))


def _copy_into(
    target: list[int],
    target_spec: GridSpec,
    source_spec: GridSpec,
    source_data: tuple[int, ...],
    *,
    occupied_threshold: int = 50,
) -> None:
    x_offset = _cell_offset(source_spec.origin_x, target_spec.origin_x, target_spec.resolution)
    y_offset = _cell_offset(source_spec.origin_y, target_spec.origin_y, target_spec.resolution)

    for y in range(source_spec.height):
        for x in range(source_spec.width):
            source_value = int(source_data[y * source_spec.width + x])
            if source_value == UNKNOWN:
                continue
            target_index = (y + y_offset) * target_spec.width + (x + x_offset)
            existing = target[target_index]
            if existing == UNKNOWN:
                target[target_index] = source_value
            elif source_value >= occupied_threshold and existing >= occupied_threshold:
                target[target_index] = max(existing, source_value)
            else:
                target[target_index] = source_value


def _cell_offset(source_origin: float, target_origin: float, resolution: float) -> int:
    return int(round((source_origin - target_origin) / resolution))
