from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import atan2, ceil, cos, floor, hypot, sin, sqrt

from sn15_bringup.mission_core import Costmap2D, Pose2DGoal, RectangularFootprint, is_footprint_pose_clear


@dataclass(frozen=True)
class ExplorationConfig:
    min_goal_distance_m: float = 0.45
    max_goal_distance_m: float = 3.0
    escape_min_goal_distance_m: float = 0.12
    frontier_min_cluster_cells: int = 3
    free_cost_threshold: int = 40
    max_traversable_cost: int = 180
    lethal_cost_threshold: int = 253
    forward_alignment_weight: float = 18.0
    reverse_alignment_penalty: float = 18.0
    heading_error_weight: float = 4.0
    max_candidate_goals: int = 24
    footprint: RectangularFootprint = RectangularFootprint(half_length_m=0.275, half_width_m=0.210, padding_m=0.04)

    def validate(self) -> None:
        if self.min_goal_distance_m < 0.0:
            raise ValueError("min_goal_distance_m must be non-negative")
        if self.escape_min_goal_distance_m < 0.0:
            raise ValueError("escape_min_goal_distance_m must be non-negative")
        if self.max_goal_distance_m <= 0.0:
            raise ValueError("max_goal_distance_m must be positive")
        if self.min_goal_distance_m > self.max_goal_distance_m:
            raise ValueError("min_goal_distance_m must be <= max_goal_distance_m")
        if self.frontier_min_cluster_cells <= 0:
            raise ValueError("frontier_min_cluster_cells must be positive")
        if not 0 <= self.free_cost_threshold < self.max_traversable_cost < self.lethal_cost_threshold <= 255:
            raise ValueError("cost thresholds must satisfy 0 <= free < traversable < lethal <= 255")
        if self.forward_alignment_weight < 0.0:
            raise ValueError("forward_alignment_weight must be non-negative")
        if self.reverse_alignment_penalty < 0.0:
            raise ValueError("reverse_alignment_penalty must be non-negative")
        if self.heading_error_weight < 0.0:
            raise ValueError("heading_error_weight must be non-negative")
        if self.max_candidate_goals <= 0:
            raise ValueError("max_candidate_goals must be positive")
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
    candidate_goals: tuple[ExplorationGoal, ...] = ()


def select_exploration_goal(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    config: ExplorationConfig | None = None,
) -> ExplorationPlan:
    return select_exploration_goals(costmap, robot, config)


def select_exploration_goals(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    config: ExplorationConfig | None = None,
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
    frontier_goals, frontier_rejected = _frontier_goals(costmap, robot, frontier_cells, reachable, config)
    coverage_goals, coverage_rejected = _coverage_goals(costmap, robot, reachable, config)
    escape_goals, escape_rejected = _escape_goals(costmap, robot, reachable, frontier_cells, config)

    if frontier_goals:
        candidates = _limited_candidates(frontier_goals, coverage_goals, escape_goals, limit=config.max_candidate_goals)
        return ExplorationPlan(candidates[0], "frontier_goal", len(reachable), len(frontier_cells), frontier_rejected, tuple(candidates))

    if coverage_goals:
        candidates = _limited_candidates(coverage_goals, escape_goals, limit=config.max_candidate_goals)
        return ExplorationPlan(candidates[0], "coverage_fallback_goal", len(reachable), len(frontier_cells), coverage_rejected, tuple(candidates))

    if escape_goals:
        candidates = _limited_candidates(escape_goals, limit=config.max_candidate_goals)
        return ExplorationPlan(
            candidates[0],
            "escape_fallback_goal",
            len(reachable),
            len(frontier_cells),
            frontier_rejected + coverage_rejected + escape_rejected,
            tuple(candidates),
        )

    rejected = frontier_rejected + coverage_rejected + escape_rejected
    if rejected:
        return ExplorationPlan(None, "all reachable exploration goals are footprint-blocked", len(reachable), len(frontier_cells), rejected)
    return ExplorationPlan(None, "no frontier or coverage goal found", len(reachable), len(frontier_cells))


def _frontier_goals(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    frontier_cells: set[tuple[int, int]],
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
) -> tuple[list[ExplorationGoal], int]:
    goals: list[ExplorationGoal] = []
    rejected = 0
    for cluster in _clusters(frontier_cells):
        if len(cluster) < config.frontier_min_cluster_cells:
            continue
        candidate = _frontier_goal_cell(costmap, robot, cluster, reachable, config)
        if candidate is None:
            rejected += 1
            continue
        candidate_cell, pose, distance_m = candidate
        unknown_neighbors = sum(_unknown_neighbor_count(costmap, cell) for cell in cluster)
        score = 3.0 * sqrt(float(len(cluster))) + 0.05 * unknown_neighbors + 0.25 * distance_m
        score += _motion_alignment_score(robot, pose, config)
        goal = ExplorationGoal(
            pose=pose,
            mode="frontier",
            score=score,
            cluster_size=len(cluster),
            distance_m=distance_m,
            reachable_cells=len(reachable),
            frontier_cells=len(frontier_cells),
        )
        goals.append(goal)
    goals.sort(key=lambda item: item.score, reverse=True)
    return goals, rejected


def _frontier_goal_cell(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    cluster: set[tuple[int, int]],
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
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
        if is_footprint_pose_clear(costmap, pose, config.footprint, config.lethal_cost_threshold, allow_unknown=False):
            return cell, pose, distance_m
    return None


def _coverage_goals(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    reachable: set[tuple[int, int]],
    config: ExplorationConfig,
) -> tuple[list[ExplorationGoal], int]:
    goals: list[ExplorationGoal] = []
    rejected = 0
    for cell in reachable:
        pose = _cell_goal_pose(costmap, cell, robot)
        distance_m = _distance(robot, pose)
        if distance_m < config.min_goal_distance_m or distance_m > config.max_goal_distance_m:
            continue
        if not is_footprint_pose_clear(costmap, pose, config.footprint, config.lethal_cost_threshold, allow_unknown=False):
            rejected += 1
            continue
        score = distance_m + _motion_alignment_score(robot, pose, config)
        goal = ExplorationGoal(
            pose=pose,
            mode="coverage",
            score=score,
            cluster_size=1,
            distance_m=distance_m,
            reachable_cells=len(reachable),
            frontier_cells=0,
        )
        goals.append(goal)
    goals.sort(key=lambda item: item.score, reverse=True)
    return goals, rejected


def _escape_goals(
    costmap: Costmap2D,
    robot: Pose2DGoal,
    reachable: set[tuple[int, int]],
    frontier_cells: set[tuple[int, int]],
    config: ExplorationConfig,
) -> tuple[list[ExplorationGoal], int]:
    goals: list[ExplorationGoal] = []
    rejected = 0
    min_distance_m = min(config.min_goal_distance_m, config.escape_min_goal_distance_m)
    for cell in reachable:
        value = _cell_value(costmap, cell[0], cell[1])
        if value is None or value > config.free_cost_threshold:
            rejected += 1
            continue
        pose = _cell_goal_pose(costmap, cell, robot)
        distance_m = _distance(robot, pose)
        if distance_m < min_distance_m or distance_m > config.max_goal_distance_m:
            continue
        if not _is_escape_pose_clear(costmap, pose, config):
            rejected += 1
            continue
        clearance_m = _clearance_to_lethal_m(costmap, cell, config)
        frontier_bias = _nearest_cell_distance_m(costmap, cell, frontier_cells) if frontier_cells else 0.0
        score = 4.0 * clearance_m + 0.35 * distance_m - 0.05 * frontier_bias
        score += _motion_alignment_score(robot, pose, config)
        goal = ExplorationGoal(
            pose=pose,
            mode="escape",
            score=score,
            cluster_size=1,
            distance_m=distance_m,
            reachable_cells=len(reachable),
            frontier_cells=len(frontier_cells),
        )
        goals.append(goal)
    goals.sort(key=lambda item: item.score, reverse=True)
    return goals, rejected


def _limited_candidates(*groups: list[ExplorationGoal], limit: int) -> list[ExplorationGoal]:
    candidates: list[ExplorationGoal] = []
    seen: set[tuple[int, int, str]] = set()
    for group in groups:
        for goal in group:
            key = (round(goal.pose.x_m * 1000), round(goal.pose.y_m * 1000), goal.mode)
            if key in seen:
                continue
            seen.add(key)
            candidates.append(goal)
            if len(candidates) >= limit:
                return candidates
    return candidates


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


def _motion_alignment_score(robot: Pose2DGoal, goal: Pose2DGoal, config: ExplorationConfig) -> float:
    travel_heading = atan2(goal.y_m - robot.y_m, goal.x_m - robot.x_m)
    heading_error = abs(_normalize_angle(travel_heading - robot.yaw_rad))
    alignment = cos(heading_error)
    return (
        config.forward_alignment_weight * max(0.0, alignment)
        - config.reverse_alignment_penalty * max(0.0, -alignment)
        - config.heading_error_weight * heading_error
    )


def _normalize_angle(angle_rad: float) -> float:
    while angle_rad > 3.141592653589793:
        angle_rad -= 6.283185307179586
    while angle_rad < -3.141592653589793:
        angle_rad += 6.283185307179586
    return angle_rad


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


def _is_escape_pose_clear(costmap: Costmap2D, pose: Pose2DGoal, config: ExplorationConfig) -> bool:
    center = _world_to_map(costmap, pose.x_m, pose.y_m)
    if center is None:
        return False
    half_length_m = config.footprint.half_length_m + config.footprint.padding_m
    half_width_m = config.footprint.half_width_m + config.footprint.padding_m
    radius_cells = int(ceil(hypot(half_length_m, half_width_m) / costmap.resolution_m))
    cos_yaw = cos(pose.yaw_rad)
    sin_yaw = sin(pose.yaw_rad)
    for my in range(center[1] - radius_cells, center[1] + radius_cells + 1):
        for mx in range(center[0] - radius_cells, center[0] + radius_cells + 1):
            world = _map_to_world(costmap, mx, my)
            if world is None:
                continue
            dx = world[0] - pose.x_m
            dy = world[1] - pose.y_m
            longitudinal_m = cos_yaw * dx + sin_yaw * dy
            lateral_m = -sin_yaw * dx + cos_yaw * dy
            if abs(longitudinal_m) > half_length_m or abs(lateral_m) > half_width_m:
                continue
            value = _cell_value(costmap, mx, my)
            if value is None or _is_unknown_value(value):
                continue
            if value >= config.lethal_cost_threshold:
                return False
    return True


def _clearance_to_lethal_m(costmap: Costmap2D, cell: tuple[int, int], config: ExplorationConfig) -> float:
    max_radius_cells = max(1, int(config.max_goal_distance_m / costmap.resolution_m))
    for radius in range(1, max_radius_cells + 1):
        for my in range(cell[1] - radius, cell[1] + radius + 1):
            for mx in range(cell[0] - radius, cell[0] + radius + 1):
                if abs(mx - cell[0]) != radius and abs(my - cell[1]) != radius:
                    continue
                value = _cell_value(costmap, mx, my)
                if value is None or value >= config.lethal_cost_threshold:
                    return float(radius) * costmap.resolution_m
    return float(max_radius_cells) * costmap.resolution_m


def _nearest_cell_distance_m(costmap: Costmap2D, cell: tuple[int, int], targets: set[tuple[int, int]]) -> float:
    if not targets:
        return 0.0
    distance_cells = min(hypot(cell[0] - other[0], cell[1] - other[1]) for other in targets)
    return distance_cells * costmap.resolution_m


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
