from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import atan2, floor, hypot

from sn15_bringup.mission_core import Costmap2D, Pose2DGoal, RectangularFootprint, is_footprint_pose_clear


@dataclass(frozen=True)
class ExplorationConfig:
    min_goal_distance_m: float = 0.45
    max_goal_distance_m: float = 3.0
    frontier_min_cluster_cells: int = 3
    free_cost_threshold: int = 40
    max_traversable_cost: int = 180
    lethal_cost_threshold: int = 253
    failed_goal_radius_m: float = 0.35
    footprint: RectangularFootprint = RectangularFootprint(half_length_m=0.30, half_width_m=0.225, padding_m=0.04)

    def validate(self) -> None:
        if self.min_goal_distance_m < 0.0:
            raise ValueError("min_goal_distance_m must be non-negative")
        if self.max_goal_distance_m <= 0.0:
            raise ValueError("max_goal_distance_m must be positive")
        if self.min_goal_distance_m > self.max_goal_distance_m:
            raise ValueError("min_goal_distance_m must be <= max_goal_distance_m")
        if self.frontier_min_cluster_cells <= 0:
            raise ValueError("frontier_min_cluster_cells must be positive")
        if not 0 <= self.free_cost_threshold < self.max_traversable_cost < self.lethal_cost_threshold <= 255:
            raise ValueError("cost thresholds must satisfy 0 <= free < traversable < lethal <= 255")
        if self.failed_goal_radius_m < 0.0:
            raise ValueError("failed_goal_radius_m must be non-negative")
        self.footprint.validate()


@dataclass(frozen=True)
class ExplorationGoal:
    pose: Pose2DGoal
    mode: str
    score: float
    cluster_size: int
    distance_m: float
    reachable_cells: int
    frontier_cells: int


@dataclass(frozen=True)
class ExplorationPlan:
    goal: ExplorationGoal | None
    reason: str
    reachable_cells: int
    frontier_cells: int
    rejected_goals: int = 0


def select_exploration_goal(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    config: ExplorationConfig | None = None,
    failed_goals: tuple[Pose2DGoal, ...] = (),
) -> ExplorationPlan:
    config = config or ExplorationConfig()
    config.validate()
    costmap.validate()
    start = _nearest_traversable_cell(costmap, robot, config)
    if start is None:
        return ExplorationPlan(None, "robot is not on or near traversable costmap space", 0, 0)

    reachable = _reachable_cells(costmap, start, config)
    if not reachable:
        return ExplorationPlan(None, "no traversable cells reachable from robot", 0, 0)

    frontier_cells = _frontier_cells(costmap, reachable, config)
    frontier_goal, frontier_rejected = _best_frontier_goal(costmap, robot, frontier_cells, reachable, config, failed_goals)
    if frontier_goal is not None:
        return ExplorationPlan(frontier_goal, "frontier_goal", len(reachable), len(frontier_cells), frontier_rejected)

    coverage_goal, coverage_rejected = _best_coverage_goal(costmap, robot, reachable, config, failed_goals)
    if coverage_goal is not None:
        return ExplorationPlan(coverage_goal, "coverage_fallback_goal", len(reachable), len(frontier_cells), coverage_rejected)

    rejected = frontier_rejected + coverage_rejected
    if rejected:
        return ExplorationPlan(None, "all reachable exploration goals are blacklisted or footprint-blocked", len(reachable), len(frontier_cells), rejected)
    return ExplorationPlan(None, "no frontier or coverage goal found", len(reachable), len(frontier_cells))


def _best_frontier_goal(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    frontier_cells: set[tuple[int, int]],
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
    failed_goals: tuple[Pose2DGoal, ...],
) -> tuple[ExplorationGoal | None, int]:
    best: ExplorationGoal | None = None
    rejected = 0
    for cluster in _clusters(frontier_cells):
        if len(cluster) < config.frontier_min_cluster_cells:
            continue
        candidate = _frontier_goal_cell(costmap, robot, cluster, reachable, config, failed_goals)
        if candidate is None:
            rejected += 1
            continue
        candidate_cell, pose, distance_m = candidate
        unknown_neighbors = sum(_unknown_neighbor_count(costmap, cell) for cell in cluster)
        score = float(len(cluster)) + 0.20 * unknown_neighbors + 0.10 * distance_m
        goal = ExplorationGoal(
            pose=pose,
            mode="frontier",
            score=score,
            cluster_size=len(cluster),
            distance_m=distance_m,
            reachable_cells=len(reachable),
            frontier_cells=len(frontier_cells),
        )
        if best is None or goal.score > best.score:
            best = goal
    return best, rejected


def _frontier_goal_cell(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    cluster: set[tuple[int, int]],
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
    failed_goals: tuple[Pose2DGoal, ...],
) -> tuple[tuple[int, int], Pose2DGoal, float] | None:
    max_setback_cells = max(1, int(0.75 / costmap.resolution_m))
    medoid = _cluster_medoid(cluster)
    candidates = sorted(
        (
            cell
            for cell in reachable
            if min(abs(cell[0] - front[0]) + abs(cell[1] - front[1]) for front in cluster) <= max_setback_cells
        ),
        key=lambda cell: (cell[0] - medoid[0]) ** 2 + (cell[1] - medoid[1]) ** 2,
    )
    for cell in candidates:
        pose = _cell_goal_pose(costmap, cell, robot)
        distance_m = _distance(robot, pose)
        if distance_m < config.min_goal_distance_m or distance_m > config.max_goal_distance_m:
            continue
        if _is_blacklisted(pose, failed_goals, config.failed_goal_radius_m):
            continue
        if is_footprint_pose_clear(costmap, pose, config.footprint, config.lethal_cost_threshold, allow_unknown=False):
            return cell, pose, distance_m
    return None


def _best_coverage_goal(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
    failed_goals: tuple[Pose2DGoal, ...],
) -> tuple[ExplorationGoal | None, int]:
    best: ExplorationGoal | None = None
    rejected = 0
    for cell in reachable:
        pose = _cell_goal_pose(costmap, cell, robot)
        distance_m = _distance(robot, pose)
        if distance_m < config.min_goal_distance_m or distance_m > config.max_goal_distance_m:
            continue
        if _is_blacklisted(pose, failed_goals, config.failed_goal_radius_m):
            rejected += 1
            continue
        if not is_footprint_pose_clear(costmap, pose, config.footprint, config.lethal_cost_threshold, allow_unknown=False):
            rejected += 1
            continue
        score = distance_m
        goal = ExplorationGoal(
            pose=pose,
            mode="coverage",
            score=score,
            cluster_size=1,
            distance_m=distance_m,
            reachable_cells=len(reachable),
            frontier_cells=0,
        )
        if best is None or goal.score > best.score:
            best = goal
    return best, rejected


def _nearest_traversable_cell(costmap: Costmap2D, robot: Pose2DGoal, config: ExplorationConfig) -> tuple[int, int] | None:
    cell = _world_to_map(costmap, robot.x_m, robot.y_m)
    if cell is None:
        return None
    if _is_traversable(costmap, cell[0], cell[1], config):
        return cell
    max_radius_cells = max(1, int(0.40 / costmap.resolution_m))
    best: tuple[int, int] | None = None
    best_dist = float("inf")
    for radius in range(1, max_radius_cells + 1):
        for my in range(cell[1] - radius, cell[1] + radius + 1):
            for mx in range(cell[0] - radius, cell[0] + radius + 1):
                if not _is_traversable(costmap, mx, my, config):
                    continue
                world = _map_to_world(costmap, mx, my)
                if world is None:
                    continue
                dist = hypot(world[0] - robot.x_m, world[1] - robot.y_m)
                if dist < best_dist:
                    best = (mx, my)
                    best_dist = dist
        if best is not None:
            return best
    return None


def _reachable_cells(costmap: Costmap2D, start: tuple[int, int], config: ExplorationConfig) -> set[tuple[int, int]]:
    visited = {start}
    queue: deque[tuple[int, int]] = deque([start])
    while queue:
        cell = queue.popleft()
        for neighbor in _neighbors4(cell):
            if neighbor in visited:
                continue
            if not _is_traversable(costmap, neighbor[0], neighbor[1], config):
                continue
            visited.add(neighbor)
            queue.append(neighbor)
    return visited


def _frontier_cells(
    costmap: Costmap2D,
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
) -> set[tuple[int, int]]:
    return {
        cell
        for cell in reachable
        if _cell_value(costmap, cell[0], cell[1]) <= config.free_cost_threshold
        and any(_is_unknown_in_map(costmap, nx, ny) for nx, ny in _neighbors4(cell))
    }


def _clusters(cells: set[tuple[int, int]]) -> list[set[tuple[int, int]]]:
    remaining = set(cells)
    clusters: list[set[tuple[int, int]]] = []
    while remaining:
        seed = remaining.pop()
        cluster = {seed}
        queue: deque[tuple[int, int]] = deque([seed])
        while queue:
            cell = queue.popleft()
            for neighbor in _neighbors8(cell):
                if neighbor not in remaining:
                    continue
                remaining.remove(neighbor)
                cluster.add(neighbor)
                queue.append(neighbor)
        clusters.append(cluster)
    return clusters


def _cluster_medoid(cluster: set[tuple[int, int]]) -> tuple[int, int]:
    cx = sum(cell[0] for cell in cluster) / len(cluster)
    cy = sum(cell[1] for cell in cluster) / len(cluster)
    return min(cluster, key=lambda cell: (cell[0] - cx) ** 2 + (cell[1] - cy) ** 2)


def _cell_goal_pose(costmap: Costmap2D, cell: tuple[int, int], robot: Pose2DGoal) -> Pose2DGoal:
    x_m, y_m = _map_to_world(costmap, cell[0], cell[1]) or (robot.x_m, robot.y_m)
    return Pose2DGoal(x_m=x_m, y_m=y_m, yaw_rad=atan2(y_m - robot.y_m, x_m - robot.x_m))


def _is_blacklisted(goal: Pose2DGoal, failed_goals: tuple[Pose2DGoal, ...], radius_m: float) -> bool:
    return any(_distance(goal, failed) <= radius_m for failed in failed_goals)


def _is_traversable(costmap: Costmap2D, mx: int, my: int, config: ExplorationConfig) -> bool:
    value = _cell_value(costmap, mx, my)
    return value is not None and not _is_unknown_value(value) and 0 <= value <= config.max_traversable_cost


def _is_unknown(costmap: Costmap2D, mx: int, my: int) -> bool:
    value = _cell_value(costmap, mx, my)
    return value is None or _is_unknown_value(value)


def _is_unknown_in_map(costmap: Costmap2D, mx: int, my: int) -> bool:
    value = _cell_value(costmap, mx, my)
    return value is not None and _is_unknown_value(value)


def _is_unknown_value(value: int) -> bool:
    return value < 0 or value == 255


def _unknown_neighbor_count(costmap: Costmap2D, cell: tuple[int, int]) -> int:
    return sum(1 for nx, ny in _neighbors8(cell) if _is_unknown(costmap, nx, ny))


def _cell_value(costmap: Costmap2D, mx: int, my: int) -> int | None:
    if mx < 0 or my < 0 or mx >= costmap.width or my >= costmap.height:
        return None
    return int(costmap.data[my * costmap.width + mx])


def _world_to_map(costmap: Costmap2D, x_m: float, y_m: float) -> tuple[int, int] | None:
    mx = floor((x_m - costmap.origin_x_m) / costmap.resolution_m)
    my = floor((y_m - costmap.origin_y_m) / costmap.resolution_m)
    if mx < 0 or my < 0 or mx >= costmap.width or my >= costmap.height:
        return None
    return mx, my


def _map_to_world(costmap: Costmap2D, mx: int, my: int) -> tuple[float, float] | None:
    if mx < 0 or my < 0 or mx >= costmap.width or my >= costmap.height:
        return None
    return (
        costmap.origin_x_m + (float(mx) + 0.5) * costmap.resolution_m,
        costmap.origin_y_m + (float(my) + 0.5) * costmap.resolution_m,
    )


def _neighbors4(cell: tuple[int, int]) -> tuple[tuple[int, int], ...]:
    x, y = cell
    return (x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)


def _neighbors8(cell: tuple[int, int]) -> tuple[tuple[int, int], ...]:
    x, y = cell
    return (
        (x + 1, y),
        (x - 1, y),
        (x, y + 1),
        (x, y - 1),
        (x + 1, y + 1),
        (x + 1, y - 1),
        (x - 1, y + 1),
        (x - 1, y - 1),
    )


def _distance(a: Pose2DGoal, b: Pose2DGoal) -> float:
    return hypot(a.x_m - b.x_m, a.y_m - b.y_m)
