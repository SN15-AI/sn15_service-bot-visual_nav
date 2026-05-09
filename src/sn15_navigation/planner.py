from __future__ import annotations

from dataclasses import dataclass, field
from heapq import heappop, heappush
from math import hypot

from .geometry import Point2D
from .occupancy_grid import GridCell, OccupancyGrid


class PlanningError(RuntimeError):
    pass


@dataclass(order=True)
class _QueueNode:
    priority: float
    cell: GridCell = field(compare=False)


class AStarPlanner:
    def __init__(self, allow_diagonal: bool = True) -> None:
        self.allow_diagonal = allow_diagonal

    def plan(self, grid: OccupancyGrid, start: Point2D, goal: Point2D) -> list[Point2D]:
        start_cell = grid.world_to_cell(start)
        goal_cell = grid.world_to_cell(goal)
        if not grid.is_traversable(start_cell):
            raise PlanningError("start is not traversable")
        if not grid.is_traversable(goal_cell):
            raise PlanningError("goal is not traversable")

        frontier: list[_QueueNode] = []
        heappush(frontier, _QueueNode(0.0, start_cell))
        came_from: dict[GridCell, GridCell | None] = {start_cell: None}
        cost_so_far: dict[GridCell, float] = {start_cell: 0.0}

        while frontier:
            current = heappop(frontier).cell
            if current == goal_cell:
                return self._reconstruct_path(grid, came_from, current)

            for neighbor, step_cost in self._neighbors(grid, current):
                new_cost = cost_so_far[current] + step_cost
                if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                    cost_so_far[neighbor] = new_cost
                    priority = new_cost + self._heuristic(neighbor, goal_cell, grid.resolution_m)
                    heappush(frontier, _QueueNode(priority, neighbor))
                    came_from[neighbor] = current

        raise PlanningError("no path found")

    def _neighbors(self, grid: OccupancyGrid, cell: GridCell) -> list[tuple[GridCell, float]]:
        offsets = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        if self.allow_diagonal:
            offsets += [(-1, -1), (-1, 1), (1, -1), (1, 1)]

        neighbors: list[tuple[GridCell, float]] = []
        for d_row, d_col in offsets:
            candidate = GridCell(cell.row + d_row, cell.col + d_col)
            if not grid.is_traversable(candidate):
                continue
            if abs(d_row) == 1 and abs(d_col) == 1:
                side_a = GridCell(cell.row + d_row, cell.col)
                side_b = GridCell(cell.row, cell.col + d_col)
                if not grid.is_traversable(side_a) or not grid.is_traversable(side_b):
                    continue
            neighbors.append((candidate, hypot(d_row, d_col) * grid.resolution_m))
        return neighbors

    @staticmethod
    def _heuristic(a: GridCell, b: GridCell, resolution_m: float) -> float:
        return hypot(a.row - b.row, a.col - b.col) * resolution_m

    @staticmethod
    def _reconstruct_path(
        grid: OccupancyGrid,
        came_from: dict[GridCell, GridCell | None],
        current: GridCell,
    ) -> list[Point2D]:
        cells = [current]
        while came_from[current] is not None:
            current = came_from[current]
            cells.append(current)
        cells.reverse()
        return [grid.cell_center(cell) for cell in cells]
