from __future__ import annotations

from dataclasses import dataclass
from math import ceil, hypot
from typing import Iterable

from .geometry import Point2D

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


@dataclass(frozen=True)
class GridCell:
    row: int
    col: int


class OccupancyGrid:
    """Small deterministic occupancy grid used by planners and tests."""

    def __init__(
        self,
        width: int,
        height: int,
        resolution_m: float,
        origin_x_m: float = 0.0,
        origin_y_m: float = 0.0,
        default: int = FREE,
    ) -> None:
        if width <= 0 or height <= 0:
            raise ValueError("grid dimensions must be positive")
        if resolution_m <= 0.0:
            raise ValueError("resolution_m must be positive")
        self.width = width
        self.height = height
        self.resolution_m = resolution_m
        self.origin_x_m = origin_x_m
        self.origin_y_m = origin_y_m
        self._data = [[default for _ in range(width)] for _ in range(height)]

    def clone(self) -> "OccupancyGrid":
        copied = OccupancyGrid(
            self.width,
            self.height,
            self.resolution_m,
            self.origin_x_m,
            self.origin_y_m,
        )
        copied._data = [row[:] for row in self._data]
        return copied

    def in_bounds(self, cell: GridCell) -> bool:
        return 0 <= cell.row < self.height and 0 <= cell.col < self.width

    def get(self, cell: GridCell) -> int:
        if not self.in_bounds(cell):
            raise IndexError(cell)
        return self._data[cell.row][cell.col]

    def set(self, cell: GridCell, value: int) -> None:
        if not self.in_bounds(cell):
            raise IndexError(cell)
        self._data[cell.row][cell.col] = value

    def set_occupied(self, cells: Iterable[GridCell]) -> None:
        for cell in cells:
            if self.in_bounds(cell):
                self.set(cell, OCCUPIED)

    def is_traversable(self, cell: GridCell, occupied_threshold: int = 50) -> bool:
        if not self.in_bounds(cell):
            return False
        value = self.get(cell)
        return value != UNKNOWN and value < occupied_threshold

    def world_to_cell(self, point: Point2D) -> GridCell:
        col = int((point.x - self.origin_x_m) // self.resolution_m)
        row = int((point.y - self.origin_y_m) // self.resolution_m)
        return GridCell(row=row, col=col)

    def cell_center(self, cell: GridCell) -> Point2D:
        return Point2D(
            self.origin_x_m + (cell.col + 0.5) * self.resolution_m,
            self.origin_y_m + (cell.row + 0.5) * self.resolution_m,
        )

    def inflated(self, radius_m: float) -> "OccupancyGrid":
        if radius_m < 0.0:
            raise ValueError("radius_m must be non-negative")
        inflated = self.clone()
        radius_cells = ceil(radius_m / self.resolution_m)
        occupied = [
            GridCell(row, col)
            for row in range(self.height)
            for col in range(self.width)
            if self._data[row][col] >= OCCUPIED
        ]
        for obstacle in occupied:
            for d_row in range(-radius_cells, radius_cells + 1):
                for d_col in range(-radius_cells, radius_cells + 1):
                    candidate = GridCell(obstacle.row + d_row, obstacle.col + d_col)
                    distance = hypot(d_row, d_col) * self.resolution_m
                    if inflated.in_bounds(candidate) and distance <= radius_m:
                        inflated.set(candidate, OCCUPIED)
        return inflated

    def rows(self) -> list[list[int]]:
        return [row[:] for row in self._data]

