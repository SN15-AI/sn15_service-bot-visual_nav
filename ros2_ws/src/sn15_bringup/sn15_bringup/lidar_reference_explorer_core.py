from __future__ import annotations

from dataclasses import dataclass
import json
from math import atan2, cos, floor, hypot, inf, pi, sin
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Pose2D:
    x_m: float
    y_m: float
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class MapMeta:
    image_path: Path
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    origin_yaw_rad: float
    negate: int
    occupied_thresh: float
    free_thresh: float
    mode: str = "trinary"


@dataclass(frozen=True)
class OccupancyMap:
    width: int
    height: int
    meta: MapMeta
    data: tuple[int, ...]

    def validate(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("map width and height must be positive")
        if self.meta.resolution_m <= 0.0:
            raise ValueError("map resolution must be positive")
        if len(self.data) != self.width * self.height:
            raise ValueError("map data length must match width * height")


@dataclass(frozen=True)
class ReferenceTransform:
    reference_home: Pose2D
    oak_home: Pose2D
    yaw_reference_to_oak_rad: float
    scale: float = 1.0

    def reference_to_oak(self, pose: Pose2D) -> Pose2D:
        dx = pose.x_m - self.reference_home.x_m
        dy = pose.y_m - self.reference_home.y_m
        c = cos(self.yaw_reference_to_oak_rad)
        s = sin(self.yaw_reference_to_oak_rad)
        return Pose2D(
            x_m=self.oak_home.x_m + self.scale * (c * dx - s * dy),
            y_m=self.oak_home.y_m + self.scale * (s * dx + c * dy),
            yaw_rad=normalize_angle(pose.yaw_rad + self.yaw_reference_to_oak_rad),
        )


@dataclass(frozen=True)
class ReferenceExplorerConfig:
    sample_spacing_m: float = 0.75
    reference_clearance_m: float = 0.35
    oak_goal_clearance_m: float = 0.25
    max_goal_distance_from_known_oak_free_m: float = 0.85
    max_goals: int = 40
    yaw_offset_rad: float | None = None
    scale: float = 1.0

    def validate(self) -> None:
        if self.sample_spacing_m <= 0.0:
            raise ValueError("sample_spacing_m must be positive")
        if self.reference_clearance_m < 0.0:
            raise ValueError("reference_clearance_m must be non-negative")
        if self.oak_goal_clearance_m < 0.0:
            raise ValueError("oak_goal_clearance_m must be non-negative")
        if self.max_goal_distance_from_known_oak_free_m < 0.0:
            raise ValueError("max_goal_distance_from_known_oak_free_m must be non-negative")
        if self.max_goals <= 0:
            raise ValueError("max_goals must be positive")
        if self.scale <= 0.0:
            raise ValueError("scale must be positive")


@dataclass(frozen=True)
class ReferenceWaypoint:
    sequence: int
    status: str
    reference_pose: Pose2D
    oak_target_pose: Pose2D
    goal_pose: Pose2D | None
    distance_to_known_oak_free_m: float | None
    reference_clearance_m: float
    note: str


@dataclass(frozen=True)
class ReferenceExplorationPlan:
    transform: ReferenceTransform
    selected_goals: tuple[ReferenceWaypoint, ...]
    all_waypoints: tuple[ReferenceWaypoint, ...]
    reference_free_samples: int
    covered_samples: int
    missing_samples: int
    blocked_samples: int


def load_map_yaml(path: str | Path) -> OccupancyMap:
    yaml_path = Path(path).expanduser()
    fields = _parse_simple_yaml(yaml_path.read_text(encoding="utf-8"))
    image_value = str(fields["image"])
    image_path = Path(image_value)
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    origin = fields.get("origin", [0.0, 0.0, 0.0])
    if not isinstance(origin, list) or len(origin) < 2:
        raise ValueError(f"{yaml_path} origin must contain at least x and y")
    meta = MapMeta(
        image_path=image_path,
        resolution_m=float(fields["resolution"]),
        origin_x_m=float(origin[0]),
        origin_y_m=float(origin[1]),
        origin_yaw_rad=float(origin[2]) if len(origin) > 2 else 0.0,
        negate=int(fields.get("negate", 0)),
        occupied_thresh=float(fields.get("occupied_thresh", 0.65)),
        free_thresh=float(fields.get("free_thresh", 0.196)),
        mode=str(fields.get("mode", "trinary")),
    )
    width, height, gray = _read_pgm(image_path)
    data = tuple(_gray_to_occupancy(gray[(height - 1 - my) * width + mx], meta) for my in range(height) for mx in range(width))
    grid = OccupancyMap(width=width, height=height, meta=meta, data=data)
    grid.validate()
    return grid


def load_home_pose(path: str | Path) -> Pose2D:
    payload = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
    pose = payload.get("pose", {})
    return Pose2D(float(pose["x_m"]), float(pose["y_m"]), float(pose.get("yaw_rad", 0.0)))


def build_reference_transform(
    reference_home: Pose2D,
    oak_home: Pose2D,
    *,
    yaw_offset_rad: float | None = None,
    scale: float = 1.0,
) -> ReferenceTransform:
    yaw = normalize_angle(oak_home.yaw_rad - reference_home.yaw_rad if yaw_offset_rad is None else yaw_offset_rad)
    return ReferenceTransform(reference_home=reference_home, oak_home=oak_home, yaw_reference_to_oak_rad=yaw, scale=scale)


def build_reference_exploration_plan(
    reference_map: OccupancyMap,
    oak_map: OccupancyMap,
    reference_home: Pose2D,
    oak_home: Pose2D,
    config: ReferenceExplorerConfig | None = None,
) -> ReferenceExplorationPlan:
    config = config or ReferenceExplorerConfig()
    config.validate()
    reference_map.validate()
    oak_map.validate()
    transform = build_reference_transform(
        reference_home,
        oak_home,
        yaw_offset_rad=config.yaw_offset_rad,
        scale=config.scale,
    )

    reference_samples = _reference_samples(reference_map, reference_home, config)
    waypoints: list[ReferenceWaypoint] = []
    selected: list[ReferenceWaypoint] = []
    covered = 0
    missing = 0
    blocked = 0
    for sequence, ref_pose in enumerate(reference_samples):
        oak_target = transform.reference_to_oak(ref_pose)
        status, distance, note = _oak_target_status(oak_map, oak_target)
        goal_pose: Pose2D | None = None
        if status == "covered":
            covered += 1
        elif status == "blocked":
            blocked += 1
        else:
            missing += 1
            staged = _nearest_clear_oak_goal(oak_map, oak_target, config)
            if staged is not None:
                goal_x, goal_y, distance = staged
                goal_pose = Pose2D(goal_x, goal_y, atan2(oak_target.y_m - goal_y, oak_target.x_m - goal_x))
                status = "frontier_stage_goal"
                note = "staged in known OAK free space and aimed toward lidar-reference missing area"
        waypoint = ReferenceWaypoint(
            sequence=sequence,
            status=status,
            reference_pose=ref_pose,
            oak_target_pose=oak_target,
            goal_pose=goal_pose,
            distance_to_known_oak_free_m=None if distance == inf else distance,
            reference_clearance_m=config.reference_clearance_m,
            note=note,
        )
        waypoints.append(waypoint)
        if goal_pose is not None and len(selected) < config.max_goals:
            selected.append(waypoint)

    return ReferenceExplorationPlan(
        transform=transform,
        selected_goals=tuple(selected),
        all_waypoints=tuple(waypoints),
        reference_free_samples=len(reference_samples),
        covered_samples=covered,
        missing_samples=missing,
        blocked_samples=blocked,
    )


def plan_to_dict(plan: ReferenceExplorationPlan) -> dict[str, Any]:
    return {
        "format": "sn15_lidar_reference_oak_explorer_plan_v1",
        "transform": {
            "reference_home": _pose_to_dict(plan.transform.reference_home),
            "oak_home": _pose_to_dict(plan.transform.oak_home),
            "yaw_reference_to_oak_rad": plan.transform.yaw_reference_to_oak_rad,
            "scale": plan.transform.scale,
        },
        "summary": {
            "selected_goals": len(plan.selected_goals),
            "all_waypoints": len(plan.all_waypoints),
            "reference_free_samples": plan.reference_free_samples,
            "covered_samples": plan.covered_samples,
            "missing_samples": plan.missing_samples,
            "blocked_samples": plan.blocked_samples,
        },
        "selected_goals": [_waypoint_to_dict(item) for item in plan.selected_goals],
        "all_waypoints": [_waypoint_to_dict(item) for item in plan.all_waypoints],
    }


def write_plan_json(plan: ReferenceExplorationPlan, path: str | Path) -> Path:
    output = Path(path).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(plan_to_dict(plan), indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return output


def world_to_cell(grid: OccupancyMap, x_m: float, y_m: float) -> tuple[int, int] | None:
    mx = floor((x_m - grid.meta.origin_x_m) / grid.meta.resolution_m)
    my = floor((y_m - grid.meta.origin_y_m) / grid.meta.resolution_m)
    if mx < 0 or my < 0 or mx >= grid.width or my >= grid.height:
        return None
    return mx, my


def cell_to_world(grid: OccupancyMap, mx: int, my: int) -> tuple[float, float] | None:
    if mx < 0 or my < 0 or mx >= grid.width or my >= grid.height:
        return None
    return (
        grid.meta.origin_x_m + (float(mx) + 0.5) * grid.meta.resolution_m,
        grid.meta.origin_y_m + (float(my) + 0.5) * grid.meta.resolution_m,
    )


def normalize_angle(angle_rad: float) -> float:
    while angle_rad > pi:
        angle_rad -= 2.0 * pi
    while angle_rad < -pi:
        angle_rad += 2.0 * pi
    return angle_rad


def _reference_samples(grid: OccupancyMap, home: Pose2D, config: ReferenceExplorerConfig) -> list[Pose2D]:
    step_cells = max(1, int(round(config.sample_spacing_m / grid.meta.resolution_m)))
    candidates: list[tuple[float, Pose2D]] = []
    for my in range(step_cells // 2, grid.height, step_cells):
        for mx in range(step_cells // 2, grid.width, step_cells):
            if not _is_free(grid, mx, my):
                continue
            clearance = _clearance_to_nonfree_m(grid, mx, my, config.reference_clearance_m)
            if clearance < config.reference_clearance_m:
                continue
            world = cell_to_world(grid, mx, my)
            if world is None:
                continue
            x_m, y_m = world
            pose = Pose2D(x_m=x_m, y_m=y_m, yaw_rad=atan2(y_m - home.y_m, x_m - home.x_m))
            candidates.append((hypot(x_m - home.x_m, y_m - home.y_m), pose))
    candidates.sort(key=lambda item: item[0])
    ordered: list[Pose2D] = []
    remaining = [pose for _, pose in candidates]
    current = home
    while remaining:
        best_index = min(range(len(remaining)), key=lambda index: hypot(remaining[index].x_m - current.x_m, remaining[index].y_m - current.y_m))
        current = remaining.pop(best_index)
        ordered.append(current)
    return ordered


def _oak_target_status(grid: OccupancyMap, pose: Pose2D) -> tuple[str, float, str]:
    cell = world_to_cell(grid, pose.x_m, pose.y_m)
    if cell is None:
        return "missing", inf, "target lies outside the current OAK map bounds"
    value = _cell_value(grid, cell[0], cell[1])
    if value == 0:
        return "covered", 0.0, "target already falls in known OAK free space"
    if value >= 100:
        return "blocked", 0.0, "target falls in occupied OAK map space"
    return "missing", inf, "target falls in unknown OAK map space"


def _nearest_clear_oak_goal(
    grid: OccupancyMap,
    target: Pose2D,
    config: ReferenceExplorerConfig,
) -> tuple[float, float, float] | None:
    center = world_to_cell(grid, target.x_m, target.y_m)
    if center is None:
        center = (
            max(0, min(grid.width - 1, floor((target.x_m - grid.meta.origin_x_m) / grid.meta.resolution_m))),
            max(0, min(grid.height - 1, floor((target.y_m - grid.meta.origin_y_m) / grid.meta.resolution_m))),
        )
    radius_cells = int(round(config.max_goal_distance_from_known_oak_free_m / grid.meta.resolution_m))
    best: tuple[float, float, float] | None = None
    for my in range(center[1] - radius_cells, center[1] + radius_cells + 1):
        for mx in range(center[0] - radius_cells, center[0] + radius_cells + 1):
            if not _is_free(grid, mx, my):
                continue
            if _clearance_to_nonfree_m(grid, mx, my, config.oak_goal_clearance_m) < config.oak_goal_clearance_m:
                continue
            world = cell_to_world(grid, mx, my)
            if world is None:
                continue
            distance = hypot(world[0] - target.x_m, world[1] - target.y_m)
            if distance > config.max_goal_distance_from_known_oak_free_m:
                continue
            if best is None or distance < best[2]:
                best = (world[0], world[1], distance)
    return best


def _clearance_to_nonfree_m(grid: OccupancyMap, mx: int, my: int, max_clearance_m: float) -> float:
    radius_cells = max(0, int(round(max_clearance_m / grid.meta.resolution_m)))
    for radius in range(radius_cells + 1):
        for y in range(my - radius, my + radius + 1):
            for x in range(mx - radius, mx + radius + 1):
                if abs(x - mx) != radius and abs(y - my) != radius:
                    continue
                if not _is_free(grid, x, y):
                    return hypot(float(x - mx), float(y - my)) * grid.meta.resolution_m
    return max_clearance_m


def _is_free(grid: OccupancyMap, mx: int, my: int) -> bool:
    return _cell_value(grid, mx, my) == 0


def _cell_value(grid: OccupancyMap, mx: int, my: int) -> int | None:
    if mx < 0 or my < 0 or mx >= grid.width or my >= grid.height:
        return None
    return grid.data[my * grid.width + mx]


def _gray_to_occupancy(value: int, meta: MapMeta) -> int:
    color = float(value) / 255.0
    occupancy = color if meta.negate else 1.0 - color
    if occupancy > meta.occupied_thresh:
        return 100
    if occupancy < meta.free_thresh:
        return 0
    return -1


def _read_pgm(path: Path) -> tuple[int, int, bytes]:
    with path.open("rb") as stream:
        magic = _next_pnm_token(stream)
        if magic not in (b"P5", b"P2"):
            raise ValueError(f"{path} is not a supported PGM file")
        width = int(_next_pnm_token(stream))
        height = int(_next_pnm_token(stream))
        max_value = int(_next_pnm_token(stream))
        if max_value <= 0 or max_value > 255:
            raise ValueError(f"{path} must be an 8-bit PGM")
        if magic == b"P5":
            raw = stream.read(width * height)
            if len(raw) != width * height:
                raise ValueError(f"{path} PGM payload is truncated")
            return width, height, raw
        values = bytes(int(_next_pnm_token(stream)) for _ in range(width * height))
        return width, height, values


def _next_pnm_token(stream) -> bytes:
    token = bytearray()
    while True:
        char = stream.read(1)
        if not char:
            if token:
                return bytes(token)
            raise ValueError("unexpected end of PNM file")
        if char == b"#":
            stream.readline()
            if token:
                return bytes(token)
            continue
        if char.isspace():
            if token:
                return bytes(token)
            continue
        token.extend(char)


def _parse_simple_yaml(text: str) -> dict[str, object]:
    fields: dict[str, object] = {}
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        key, value = line.split(":", 1)
        fields[key.strip()] = _parse_yaml_value(value.strip())
    return fields


def _parse_yaml_value(value: str) -> object:
    if value.startswith("[") and value.endswith("]"):
        inner = value[1:-1].strip()
        if not inner:
            return []
        return [_parse_yaml_value(part.strip()) for part in inner.split(",")]
    if (value.startswith('"') and value.endswith('"')) or (value.startswith("'") and value.endswith("'")):
        return value[1:-1]
    try:
        if any(char in value.lower() for char in (".", "e")):
            return float(value)
        return int(value)
    except ValueError:
        return value


def _pose_to_dict(pose: Pose2D) -> dict[str, float]:
    return {"x_m": pose.x_m, "y_m": pose.y_m, "yaw_rad": pose.yaw_rad}


def _waypoint_to_dict(waypoint: ReferenceWaypoint) -> dict[str, Any]:
    return {
        "sequence": waypoint.sequence,
        "status": waypoint.status,
        "reference_pose": _pose_to_dict(waypoint.reference_pose),
        "oak_target_pose": _pose_to_dict(waypoint.oak_target_pose),
        "goal_pose": None if waypoint.goal_pose is None else _pose_to_dict(waypoint.goal_pose),
        "distance_to_known_oak_free_m": waypoint.distance_to_known_oak_free_m,
        "reference_clearance_m": waypoint.reference_clearance_m,
        "note": waypoint.note,
    }
