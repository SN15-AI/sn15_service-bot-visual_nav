from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field
from collections import deque
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw

from sn15_navigation.geometry import Point2D
from sn15_navigation.occupancy_grid import FREE, UNKNOWN, GridCell, OccupancyGrid
from sn15_navigation.planner import AStarPlanner, PlanningError


ANNOTATION_FORMAT = "sn15_map_annotations_v1"
PLAN_FORMAT = "sn15_path_preview_v1"


@dataclass(frozen=True)
class MapPoint:
    x_m: float
    y_m: float

    def point(self) -> Point2D:
        return Point2D(self.x_m, self.y_m)


@dataclass(frozen=True)
class PolygonZone:
    id: str
    label: str
    points: list[MapPoint]
    zone_type: str = "keepout"

    def __post_init__(self) -> None:
        if self.zone_type not in {"keepout", "slow"}:
            raise ValueError(f"unsupported zone_type: {self.zone_type}")
        if len(self.points) < 3:
            raise ValueError("polygon zones require at least three points")


@dataclass(frozen=True)
class NamedGoal:
    id: str
    label: str
    pose: MapPoint
    yaw_deg: float = 0.0


@dataclass(frozen=True)
class MapAnnotations:
    zones: list[PolygonZone] = field(default_factory=list)
    goals: list[NamedGoal] = field(default_factory=list)

    def keepout_zones(self) -> list[PolygonZone]:
        return [zone for zone in self.zones if zone.zone_type == "keepout"]

    def slow_zones(self) -> list[PolygonZone]:
        return [zone for zone in self.zones if zone.zone_type == "slow"]


@dataclass(frozen=True)
class AnnotatedPathPreview:
    format: str
    start: MapPoint
    goal: MapPoint
    path: list[MapPoint]
    distance_m: float
    warnings: list[str]


class MapContractError(ValueError):
    pass


def annotations_path(canonical_dir: Path) -> Path:
    if canonical_dir.suffix.lower() in {".yaml", ".yml"}:
        return canonical_dir.with_name(f"{canonical_dir.stem}.annotations.json")
    return canonical_dir / "annotations.json"


def load_annotations(canonical_dir: Path) -> MapAnnotations:
    path = annotations_path(canonical_dir)
    if not path.exists():
        return MapAnnotations()
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("format") != ANNOTATION_FORMAT:
        raise MapContractError(f"unsupported annotation format: {payload.get('format')}")
    return annotations_from_payload(payload)


def save_annotations(canonical_dir: Path, annotations: MapAnnotations) -> Path:
    canonical_dir.mkdir(parents=True, exist_ok=True)
    path = annotations_path(canonical_dir)
    payload = {
        "format": ANNOTATION_FORMAT,
        "zones": [_zone_to_payload(zone) for zone in annotations.zones],
        "goals": [_goal_to_payload(goal) for goal in annotations.goals],
    }
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    return path


def annotations_from_payload(payload: dict[str, Any]) -> MapAnnotations:
    zones = [
        PolygonZone(
            id=_required_string(item, "id"),
            label=_required_string(item, "label"),
            zone_type=str(item.get("zone_type", "keepout")),
            points=[_point_from_payload(point) for point in item.get("points", [])],
        )
        for item in payload.get("zones", [])
    ]
    goals = [
        NamedGoal(
            id=_required_string(item, "id"),
            label=_required_string(item, "label"),
            pose=_point_from_payload(item.get("pose", {})),
            yaw_deg=float(item.get("yaw_deg", 0.0)),
        )
        for item in payload.get("goals", [])
    ]
    return MapAnnotations(zones=zones, goals=goals)


def load_canonical_grid(canonical_dir: Path, annotations: MapAnnotations | None = None) -> tuple[OccupancyGrid, dict[str, Any]]:
    if canonical_dir.suffix.lower() in {".yaml", ".yml"}:
        return load_ros_static_grid(canonical_dir, annotations)

    metadata_path = canonical_dir / "map.json"
    image_path = canonical_dir / "map.png"
    if not metadata_path.exists() or not image_path.exists():
        raise MapContractError("static map image and metadata are required before planning")

    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    resolution_m = float(metadata["resolution_m"])
    origin_x_m = float(metadata.get("origin_x_m", 0.0))
    origin_y_m = float(metadata.get("origin_y_m", 0.0))
    image = Image.open(image_path).convert("RGB")
    grid = OccupancyGrid(
        width=image.width,
        height=image.height,
        resolution_m=resolution_m,
        origin_x_m=origin_x_m,
        origin_y_m=origin_y_m,
        default=-1,
    )

    pixels = image.load()
    for pixel_y in range(image.height):
        row = image.height - 1 - pixel_y
        for col in range(image.width):
            red, green, blue = pixels[col, pixel_y]
            if _is_occupied_pixel(red, green, blue):
                grid.set_occupied([grid_cell(row, col)])
            elif _is_free_pixel(red, green, blue):
                grid.set(grid_cell(row, col), 0)

    if annotations is not None:
        apply_keepout_annotations(grid, annotations)
    return grid, metadata


def load_ros_static_grid(map_yaml_path: Path, annotations: MapAnnotations | None = None) -> tuple[OccupancyGrid, dict[str, Any]]:
    metadata = load_ros_static_map_metadata(map_yaml_path)
    image = Image.open(metadata["_image_path"]).convert("L")
    width = int(metadata["width_px"])
    height = int(metadata["height_px"])
    grid = OccupancyGrid(
        width=width,
        height=height,
        resolution_m=float(metadata["resolution_m"]),
        origin_x_m=float(metadata.get("origin_x_m", 0.0)),
        origin_y_m=float(metadata.get("origin_y_m", 0.0)),
        default=UNKNOWN,
    )

    negate = int(metadata.get("negate", 0))
    occupied_thresh = float(metadata.get("occupied_thresh", 0.65))
    free_thresh = float(metadata.get("free_thresh", 0.25))
    pixels = image.load()
    for pixel_y in range(height):
        row = height - 1 - pixel_y
        for col in range(width):
            value = int(pixels[col, pixel_y])
            occupancy = (value / 255.0) if negate else ((255 - value) / 255.0)
            if occupancy > occupied_thresh:
                grid.set_occupied([grid_cell(row, col)])
            elif occupancy < free_thresh:
                grid.set(grid_cell(row, col), FREE)

    if annotations is not None:
        apply_keepout_annotations(grid, annotations)

    payload = {key: value for key, value in metadata.items() if not key.startswith("_")}
    return grid, payload


def load_ros_static_map_metadata(map_yaml_path: Path) -> dict[str, Any]:
    payload = _load_simple_yaml(map_yaml_path)
    image_value = str(payload["image"])
    image_path = Path(image_value)
    if not image_path.is_absolute():
        image_path = map_yaml_path.parent / image_path
    if not image_path.exists():
        raise MapContractError(f"static map image is missing: {image_path}")
    image = Image.open(image_path)
    origin = payload.get("origin", [0.0, 0.0, 0.0])
    if not isinstance(origin, list) or len(origin) < 2:
        raise MapContractError("ROS map YAML origin must contain at least x and y")
    return {
        "format": "ros_occupancy_map_yaml_v1",
        "source_survey": map_yaml_path.stem,
        "map_yaml": str(map_yaml_path),
        "image": str(image_path),
        "_image_path": image_path,
        "frame_id": str(payload.get("frame_id", "odom")),
        "width_px": int(image.width),
        "height_px": int(image.height),
        "resolution_m": float(payload["resolution"]),
        "origin_x_m": float(origin[0]),
        "origin_y_m": float(origin[1]),
        "origin_yaw_rad": float(origin[2]) if len(origin) >= 3 else 0.0,
        "negate": int(payload.get("negate", 0)),
        "occupied_thresh": float(payload.get("occupied_thresh", 0.65)),
        "free_thresh": float(payload.get("free_thresh", 0.25)),
    }


def _load_simple_yaml(path: Path) -> dict[str, Any]:
    try:
        import yaml  # type: ignore

        payload = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(payload, dict):
            raise MapContractError(f"static map YAML must be a mapping: {path}")
        return payload
    except ModuleNotFoundError:
        return _load_minimal_ros_map_yaml(path)


def _load_minimal_ros_map_yaml(path: Path) -> dict[str, Any]:
    payload: dict[str, Any] = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        if ":" not in line:
            raise MapContractError(f"unsupported ROS map YAML line: {raw_line}")
        key, value = line.split(":", 1)
        key = key.strip()
        value = value.strip()
        if value.startswith("[") and value.endswith("]"):
            payload[key] = [float(item.strip()) for item in value[1:-1].split(",") if item.strip()]
        elif key in {"resolution", "occupied_thresh", "free_thresh"}:
            payload[key] = float(value)
        elif key == "negate":
            payload[key] = int(value)
        else:
            payload[key] = value.strip("\"'")
    return payload


def build_path_preview(
    canonical_dir: Path,
    start: MapPoint,
    goal: MapPoint,
    *,
    robot_radius_m: float = 0.40,
    snap_radius_m: float = 0.75,
    annotations: MapAnnotations | None = None,
) -> AnnotatedPathPreview:
    annotations = annotations if annotations is not None else load_annotations(canonical_dir)
    grid, _metadata = load_canonical_grid(canonical_dir, annotations)
    if robot_radius_m < 0.0:
        raise MapContractError("robot_radius_m must be non-negative")
    if snap_radius_m < 0.0:
        raise MapContractError("snap_radius_m must be non-negative")
    planning_grid = grid.inflated(robot_radius_m)
    snapped_start, start_snapped = snap_to_nearest_traversable(planning_grid, start, max_radius_m=snap_radius_m)
    snapped_goal, goal_snapped = snap_to_nearest_traversable(planning_grid, goal, max_radius_m=snap_radius_m)
    planner = AStarPlanner(allow_diagonal=True)
    try:
        path = planner.plan(planning_grid, snapped_start.point(), snapped_goal.point())
    except PlanningError as exc:
        raise MapContractError(str(exc)) from exc

    map_path = [MapPoint(point.x, point.y) for point in path]
    distance_m = sum(a.point().distance_to(b.point()) for a, b in zip(map_path, map_path[1:]))
    warnings = []
    if not annotations.keepout_zones():
        warnings.append("no keepout zones have been annotated yet")
    if not annotations.goals:
        warnings.append("no named destination goals have been annotated yet")
    if start_snapped:
        warnings.append("start was moved to the nearest traversable map cell")
    if goal_snapped:
        warnings.append("goal was moved to the nearest traversable map cell")
    return AnnotatedPathPreview(
        format=PLAN_FORMAT,
        start=snapped_start,
        goal=snapped_goal,
        path=map_path,
        distance_m=distance_m,
        warnings=warnings,
    )


def suggest_path_preview(
    canonical_dir: Path,
    *,
    robot_radius_m: float = 0.40,
    annotations: MapAnnotations | None = None,
) -> AnnotatedPathPreview:
    annotations = annotations if annotations is not None else load_annotations(canonical_dir)
    grid, _metadata = load_canonical_grid(canonical_dir, annotations)
    if robot_radius_m < 0.0:
        raise MapContractError("robot_radius_m must be non-negative")
    planning_grid = grid.inflated(robot_radius_m)
    components = _traversable_components(planning_grid)
    if not components:
        raise MapContractError("no traversable space found after robot-radius inflation")

    interior_components = [component for component in components if not _component_touches_border(component, planning_grid)]
    usable_components = [component for component in interior_components if len(component) >= 20]
    warning = ""
    if usable_components:
        component = max(usable_components, key=len)
    else:
        component = max(components, key=len)
        warning = "suggested path is in a border-connected free region; current map has no large interior traversable region after robot-radius inflation"

    start_cell, goal_cell = _component_diameter_endpoints(component, planning_grid)
    start_point = planning_grid.cell_center(start_cell)
    goal_point = planning_grid.cell_center(goal_cell)
    preview = build_path_preview(
        canonical_dir,
        MapPoint(start_point.x, start_point.y),
        MapPoint(goal_point.x, goal_point.y),
        robot_radius_m=robot_radius_m,
        snap_radius_m=0.0,
        annotations=annotations,
    )
    warnings = ["auto-selected traversable start and goal from the current inflated map"]
    if warning:
        warnings.append(warning)
    warnings.extend(preview.warnings)
    return AnnotatedPathPreview(
        format=preview.format,
        start=preview.start,
        goal=preview.goal,
        path=preview.path,
        distance_m=preview.distance_m,
        warnings=warnings,
    )


def snap_to_nearest_traversable(grid: OccupancyGrid, point: MapPoint, *, max_radius_m: float) -> tuple[MapPoint, bool]:
    start_cell = grid.world_to_cell(point.point())
    if grid.is_traversable(start_cell):
        return point, False

    max_radius_cells = max(1, int(max_radius_m / grid.resolution_m))
    best_cell: GridCell | None = None
    best_distance_m: float | None = None
    for radius in range(1, max_radius_cells + 1):
        candidates: list[GridCell] = []
        for d_row in range(-radius, radius + 1):
            candidates.append(GridCell(start_cell.row + d_row, start_cell.col - radius))
            candidates.append(GridCell(start_cell.row + d_row, start_cell.col + radius))
        for d_col in range(-radius + 1, radius):
            candidates.append(GridCell(start_cell.row - radius, start_cell.col + d_col))
            candidates.append(GridCell(start_cell.row + radius, start_cell.col + d_col))
        for candidate in candidates:
            if not grid.is_traversable(candidate):
                continue
            candidate_point = grid.cell_center(candidate)
            distance_m = point.point().distance_to(candidate_point)
            if distance_m <= max_radius_m and (best_distance_m is None or distance_m < best_distance_m):
                best_cell = candidate
                best_distance_m = distance_m
        if best_cell is not None:
            snapped = grid.cell_center(best_cell)
            return MapPoint(snapped.x, snapped.y), True

    raise MapContractError(f"no traversable cell within {max_radius_m:.2f} m of selected point")


def _traversable_components(grid: OccupancyGrid) -> list[list[GridCell]]:
    seen: set[GridCell] = set()
    components: list[list[GridCell]] = []
    for row in range(grid.height):
        for col in range(grid.width):
            cell = GridCell(row, col)
            if cell in seen or not grid.is_traversable(cell):
                continue
            queue: deque[GridCell] = deque([cell])
            seen.add(cell)
            component: list[GridCell] = []
            while queue:
                current = queue.popleft()
                component.append(current)
                for neighbor in _grid_neighbors4(current):
                    if neighbor in seen or not grid.is_traversable(neighbor):
                        continue
                    seen.add(neighbor)
                    queue.append(neighbor)
            components.append(component)
    return components


def _component_touches_border(component: list[GridCell], grid: OccupancyGrid) -> bool:
    return any(cell.row == 0 or cell.col == 0 or cell.row == grid.height - 1 or cell.col == grid.width - 1 for cell in component)


def _component_diameter_endpoints(component: list[GridCell], grid: OccupancyGrid) -> tuple[GridCell, GridCell]:
    component_set = set(component)
    first = component[0]
    a = _farthest_cell_by_graph_distance(first, component_set)
    b = _farthest_cell_by_graph_distance(a, component_set)
    if a == b:
        return a, b
    return a, b


def _farthest_cell_by_graph_distance(start: GridCell, component: set[GridCell]) -> GridCell:
    queue: deque[tuple[GridCell, int]] = deque([(start, 0)])
    seen = {start}
    farthest = start
    farthest_distance = 0
    while queue:
        current, distance = queue.popleft()
        if distance > farthest_distance:
            farthest = current
            farthest_distance = distance
        for neighbor in _grid_neighbors4(current):
            if neighbor not in component or neighbor in seen:
                continue
            seen.add(neighbor)
            queue.append((neighbor, distance + 1))
    return farthest


def _grid_neighbors4(cell: GridCell) -> tuple[GridCell, GridCell, GridCell, GridCell]:
    return (
        GridCell(cell.row - 1, cell.col),
        GridCell(cell.row + 1, cell.col),
        GridCell(cell.row, cell.col - 1),
        GridCell(cell.row, cell.col + 1),
    )


def apply_keepout_annotations(grid: OccupancyGrid, annotations: MapAnnotations) -> None:
    if not annotations.keepout_zones():
        return
    mask = Image.new("1", (grid.width, grid.height), 0)
    draw = ImageDraw.Draw(mask)
    for zone in annotations.keepout_zones():
        draw.polygon([world_to_pixel(grid, point) for point in zone.points], fill=1)
    mask_pixels = mask.load()
    occupied = []
    for pixel_y in range(grid.height):
        row = grid.height - 1 - pixel_y
        for col in range(grid.width):
            if mask_pixels[col, pixel_y]:
                occupied.append(grid_cell(row, col))
    grid.set_occupied(occupied)


def world_to_pixel(grid: OccupancyGrid, point: MapPoint) -> tuple[int, int]:
    col = int((point.x_m - grid.origin_x_m) / grid.resolution_m)
    row = int((point.y_m - grid.origin_y_m) / grid.resolution_m)
    pixel_y = grid.height - 1 - row
    return col, pixel_y


def pixel_to_world(metadata: dict[str, Any], pixel_x: float, pixel_y: float) -> MapPoint:
    width = int(metadata["width_px"])
    height = int(metadata["height_px"])
    resolution = float(metadata["resolution_m"])
    origin_x = float(metadata.get("origin_x_m", 0.0))
    origin_y = float(metadata.get("origin_y_m", 0.0))
    if pixel_x < 0 or pixel_y < 0 or pixel_x >= width or pixel_y >= height:
        raise MapContractError("pixel is outside static map bounds")
    x_m = origin_x + (pixel_x + 0.5) * resolution
    y_m = origin_y + (height - pixel_y - 0.5) * resolution
    return MapPoint(x_m=x_m, y_m=y_m)


def path_to_payload(preview: AnnotatedPathPreview, metadata: dict[str, Any]) -> dict[str, Any]:
    grid = OccupancyGrid(
        width=int(metadata["width_px"]),
        height=int(metadata["height_px"]),
        resolution_m=float(metadata["resolution_m"]),
        origin_x_m=float(metadata.get("origin_x_m", 0.0)),
        origin_y_m=float(metadata.get("origin_y_m", 0.0)),
    )
    return {
        **asdict(preview),
        "path_pixels": [{"x": x, "y": y} for x, y in (world_to_pixel(grid, point) for point in preview.path)],
    }


def annotations_to_payload(annotations: MapAnnotations) -> dict[str, Any]:
    return {
        "format": ANNOTATION_FORMAT,
        "zones": [_zone_to_payload(zone) for zone in annotations.zones],
        "goals": [_goal_to_payload(goal) for goal in annotations.goals],
    }


def grid_cell(row: int, col: int) -> GridCell:
    return GridCell(row=row, col=col)


def _is_occupied_pixel(red: int, green: int, blue: int) -> bool:
    return red >= 150 and green <= 100 and blue <= 100


def _is_free_pixel(red: int, green: int, blue: int) -> bool:
    return red >= 220 and green >= 220 and blue >= 220


def _zone_to_payload(zone: PolygonZone) -> dict[str, Any]:
    return {
        "id": zone.id,
        "label": zone.label,
        "zone_type": zone.zone_type,
        "points": [asdict(point) for point in zone.points],
    }


def _goal_to_payload(goal: NamedGoal) -> dict[str, Any]:
    return {
        "id": goal.id,
        "label": goal.label,
        "pose": asdict(goal.pose),
        "yaw_deg": goal.yaw_deg,
    }


def _point_from_payload(payload: dict[str, Any]) -> MapPoint:
    return MapPoint(x_m=float(payload["x_m"]), y_m=float(payload["y_m"]))


def _required_string(payload: dict[str, Any], key: str) -> str:
    value = str(payload.get(key, "")).strip()
    if not value:
        raise MapContractError(f"{key} is required")
    return value
