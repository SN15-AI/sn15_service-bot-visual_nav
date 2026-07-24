from __future__ import annotations

from dataclasses import dataclass
import json
from math import cos, isfinite, pi, sin
from pathlib import Path
from typing import Any


PATROL_CONFIRM = "SN15_PATROL"
PATROL_MODE_NORMAL = "normal"
PATROL_MODE_RETURN_HOME = "return_home"
PATROL_MODE_TABLE_COUNTER = "table_counter"
MAX_TABLE_WAYPOINTS = 10
TRIP_MODE_TABLE_COUNTER = "mode1"
TRIP_MODE_MULTI_TABLE_COUNTER = "mode2"
TRIP_MODE_TABLE_HOME = "mode3"
TRIP_MODE_MULTI_TABLE_HOME = "mode4"


@dataclass(frozen=True)
class PatrolWaypoint:
    name: str
    x_m: float
    y_m: float
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class PatrolRoute:
    frame_id: str
    loop: bool
    waypoints: tuple[PatrolWaypoint, ...]
    mode: str = PATROL_MODE_NORMAL
    home_waypoint_name: str = ""
    counter_waypoint_name: str = ""


@dataclass(frozen=True)
class PatrolMissionConfig:
    enabled: bool = False
    patrol_confirm: str = ""
    points_path: str = ""
    frame_id: str = "map"
    action_server: str = "navigate_to_pose"
    behavior_tree: str = ""
    server_timeout_s: float = 10.0
    auto_start: bool = False
    auto_start_delay_s: float = 3.0
    wait_at_waypoint_s: float = 1.0
    named_destination_wait_s: float = 30.0
    goal_timeout_s: float = 0.0
    retry_failed_goals: bool = True
    failed_goal_retry_delay_s: float = 2.0
    loop: bool = True
    require_vslam_ready: bool = True
    vslam_health_topic: str = "/sn15_vslam_gate/health"
    vslam_health_timeout_s: float = 2.0
    require_navigation_supervisor_ready: bool = True
    navigation_supervisor_topic: str = "/sn15_navigation_supervisor/state"
    navigation_supervisor_timeout_s: float = 2.0

    def validate(self) -> None:
        if self.enabled and self.patrol_confirm != PATROL_CONFIRM:
            raise ValueError("enabled patrol mission requires patrol_confirm=SN15_PATROL")
        if not self.points_path:
            raise ValueError("points_path must not be empty")
        if not self.frame_id:
            raise ValueError("frame_id must not be empty")
        if not self.action_server:
            raise ValueError("action_server must not be empty")
        if self.server_timeout_s <= 0.0:
            raise ValueError("server_timeout_s must be positive")
        if self.auto_start_delay_s < 0.0:
            raise ValueError("auto_start_delay_s must be non-negative")
        if self.wait_at_waypoint_s < 0.0:
            raise ValueError("wait_at_waypoint_s must be non-negative")
        if self.named_destination_wait_s < 0.0:
            raise ValueError("named_destination_wait_s must be non-negative")
        if self.goal_timeout_s < 0.0:
            raise ValueError("goal_timeout_s must be non-negative")
        if self.failed_goal_retry_delay_s < 0.0:
            raise ValueError("failed_goal_retry_delay_s must be non-negative")
        if self.vslam_health_timeout_s <= 0.0:
            raise ValueError("vslam_health_timeout_s must be positive")
        if self.navigation_supervisor_timeout_s <= 0.0:
            raise ValueError("navigation_supervisor_timeout_s must be positive")


def load_patrol_route(path: str | Path, default_frame_id: str = "map", default_loop: bool = True) -> PatrolRoute:
    path = Path(path)
    text = path.read_text(encoding="utf-8")
    if path.suffix.lower() == ".json":
        payload = json.loads(text)
        return parse_patrol_route(payload, default_frame_id=default_frame_id, default_loop=default_loop)
    return parse_patrol_text(text, default_frame_id=default_frame_id, default_loop=default_loop)


def yaw_to_quaternion_z_w(yaw_rad: float) -> tuple[float, float]:
    return sin(yaw_rad / 2.0), cos(yaw_rad / 2.0)


def table_counter_trip_waypoints(route: PatrolRoute, target_names: str) -> tuple[PatrolWaypoint, ...]:
    return service_trip_waypoints(route, target_names)


def service_trip_waypoints(route: PatrolRoute, target_names: str) -> tuple[PatrolWaypoint, ...]:
    if route.mode != PATROL_MODE_TABLE_COUNTER:
        raise ValueError("service trip selection requires mode=table_counter")
    if not route.home_waypoint_name or not route.counter_waypoint_name:
        raise ValueError("table_counter commands require home=<name> and counter=<name>")
    home = _unique_waypoint_by_name(route.waypoints, route.home_waypoint_name)
    counter = _unique_waypoint_by_name(route.waypoints, route.counter_waypoint_name)
    trip_mode, selection = _trip_mode_and_selection(target_names)
    normalized_target = selection.strip().lower().replace("-", "_")
    if normalized_target in ("all", "all_tables", "tables"):
        if trip_mode in (TRIP_MODE_TABLE_COUNTER, TRIP_MODE_TABLE_HOME):
            raise ValueError(f"{trip_mode} requires exactly one table")
        if trip_mode == TRIP_MODE_MULTI_TABLE_HOME:
            tables = tuple(waypoint for waypoint in route.waypoints if _table_index(waypoint.name) is not None)
            return (*tables, home)
        return route.waypoints
    selected_names = _selection_names(normalized_target)
    if trip_mode in (TRIP_MODE_TABLE_COUNTER, TRIP_MODE_TABLE_HOME) and len(selected_names) != 1:
        raise ValueError(f"{trip_mode} requires exactly one table")
    if len(selected_names) == 1:
        target = _unique_waypoint_by_name(route.waypoints, selected_names[0])
        if target.name == home.name:
            return (home,)
        if target.name == counter.name:
            return (counter, home)
        if _table_index(target.name) is not None:
            if trip_mode == TRIP_MODE_TABLE_HOME:
                return (target, home)
            return (target, counter, home)
        raise ValueError(f"'{target_names}' is not a table, counter, or home waypoint")
    selected_tables: list[PatrolWaypoint] = []
    seen: set[str] = set()
    for name in selected_names:
        target = _unique_waypoint_by_name(route.waypoints, name)
        if _table_index(target.name) is None:
            raise ValueError(f"multi-table commands may only include table waypoints: {name}")
        if target.name in seen:
            raise ValueError(f"table waypoint is duplicated in command: {target.name}")
        selected_tables.append(target)
        seen.add(target.name)
    if trip_mode == TRIP_MODE_MULTI_TABLE_HOME:
        return (*selected_tables, home)
    return (*selected_tables, counter, home)


def parse_patrol_route(payload: dict[str, Any], default_frame_id: str = "map", default_loop: bool = True) -> PatrolRoute:
    if not isinstance(payload, dict):
        raise ValueError("patrol file must contain a JSON object")
    frame_id = str(payload.get("frame_id", default_frame_id)).strip()
    if not frame_id:
        raise ValueError("frame_id must not be empty")
    loop = bool(payload.get("loop", default_loop))
    mode = _normalize_mode(str(payload.get("mode", PATROL_MODE_NORMAL)))
    home_waypoint_name = str(payload.get("home", payload.get("home_waypoint_name", ""))).strip()
    counter_waypoint_name = str(payload.get("counter", payload.get("counter_waypoint_name", "counter"))).strip()
    raw_waypoints = payload.get("waypoints")
    if not isinstance(raw_waypoints, list):
        raise ValueError("waypoints must be a list")
    waypoints = tuple(_parse_waypoint(index, item) for index, item in enumerate(raw_waypoints))
    return _build_route(
        frame_id=frame_id,
        loop=loop,
        waypoints=waypoints,
        mode=mode,
        home_waypoint_name=home_waypoint_name,
        counter_waypoint_name=counter_waypoint_name,
    )


def parse_patrol_text(text: str, default_frame_id: str = "map", default_loop: bool = True) -> PatrolRoute:
    waypoints: list[PatrolWaypoint] = []
    frame_id = default_frame_id
    loop = default_loop
    mode = PATROL_MODE_NORMAL
    home_waypoint_name = ""
    counter_waypoint_name = "counter"
    for line_number, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        if line.startswith("frame_id="):
            frame_id = line.split("=", 1)[1].strip()
            if not frame_id:
                raise ValueError(f"line {line_number}: frame_id must not be empty")
            continue
        if line.startswith("loop="):
            loop = line.split("=", 1)[1].strip().lower() in ("true", "1", "yes", "y")
            continue
        if line.startswith("mode="):
            mode = _normalize_mode(line.split("=", 1)[1])
            continue
        if line.startswith("home="):
            home_waypoint_name = line.split("=", 1)[1].strip()
            if not home_waypoint_name:
                raise ValueError(f"line {line_number}: home must not be empty")
            continue
        if line.startswith("counter="):
            counter_waypoint_name = line.split("=", 1)[1].strip()
            if not counter_waypoint_name:
                raise ValueError(f"line {line_number}: counter must not be empty")
            continue
        parts = [part.strip() for part in line.replace(",", " ").split() if part.strip()]
        waypoints.append(_parse_text_waypoint(line_number, len(waypoints), parts))
    return _build_route(
        frame_id=frame_id,
        loop=loop,
        waypoints=tuple(waypoints),
        mode=mode,
        home_waypoint_name=home_waypoint_name,
        counter_waypoint_name=counter_waypoint_name,
    )


def _normalize_mode(value: str) -> str:
    mode = value.strip().lower().replace("-", "_")
    if mode in ("", PATROL_MODE_NORMAL):
        return PATROL_MODE_NORMAL
    if mode in (PATROL_MODE_RETURN_HOME, "return_to_home", "home_return"):
        return PATROL_MODE_RETURN_HOME
    if mode in (PATROL_MODE_TABLE_COUNTER, "table_to_counter", "tables_to_counter", "service_table_counter"):
        return PATROL_MODE_TABLE_COUNTER
    raise ValueError(f"unsupported patrol mode: {value}")


def _build_route(
    *,
    frame_id: str,
    loop: bool,
    waypoints: tuple[PatrolWaypoint, ...],
    mode: str,
    home_waypoint_name: str,
    counter_waypoint_name: str,
) -> PatrolRoute:
    if mode == PATROL_MODE_NORMAL:
        if len(waypoints) < 2:
            raise ValueError("patrol needs at least two waypoints")
        return PatrolRoute(frame_id=frame_id, loop=loop, waypoints=waypoints, mode=mode)
    if not home_waypoint_name:
        raise ValueError(f"{mode} patrol mode requires home=<waypoint_name>")
    home = _find_home_waypoint(waypoints, home_waypoint_name)
    if mode == PATROL_MODE_TABLE_COUNTER:
        counter = _find_named_waypoint(waypoints, counter_waypoint_name or "counter", "counter")
        tables = _table_waypoints(waypoints, home.name, counter.name)
        return PatrolRoute(
            frame_id=frame_id,
            loop=loop,
            waypoints=(*tables, counter, home),
            mode=mode,
            home_waypoint_name=home.name,
            counter_waypoint_name=counter.name,
        )
    if mode != PATROL_MODE_RETURN_HOME:
        raise ValueError(f"unsupported patrol mode: {mode}")
    destinations = tuple(waypoint for waypoint in waypoints if waypoint.name != home.name)
    if not destinations:
        raise ValueError("return_home patrol mode needs at least one destination besides home")
    expanded: list[PatrolWaypoint] = [home]
    for index, destination in enumerate(destinations):
        expanded.append(destination)
        if not loop or index < len(destinations) - 1:
            expanded.append(home)
    return PatrolRoute(
        frame_id=frame_id,
        loop=loop,
        waypoints=tuple(expanded),
        mode=mode,
        home_waypoint_name=home.name,
    )


def _find_home_waypoint(waypoints: tuple[PatrolWaypoint, ...], home_waypoint_name: str) -> PatrolWaypoint:
    return _find_named_waypoint(waypoints, home_waypoint_name, "home")


def _find_named_waypoint(waypoints: tuple[PatrolWaypoint, ...], name: str, label: str) -> PatrolWaypoint:
    matches = tuple(waypoint for waypoint in waypoints if waypoint.name == name)
    if not matches:
        raise ValueError(f"{label} waypoint not found: {name}")
    if len(matches) > 1:
        raise ValueError(f"{label} waypoint name is duplicated: {name}")
    return matches[0]


def _unique_waypoint_by_name(waypoints: tuple[PatrolWaypoint, ...], name: str) -> PatrolWaypoint:
    requested = name.strip()
    matches: dict[str, PatrolWaypoint] = {}
    for waypoint in waypoints:
        matches.setdefault(waypoint.name, waypoint)
    if requested not in matches:
        for alias in _table_aliases(requested):
            if alias in matches:
                requested = alias
                break
    if requested not in matches:
        available = ", ".join(sorted(matches)) or "none"
        raise ValueError(f"unknown waypoint '{name}'. available: {available}")
    return matches[requested]


def _selection_names(value: str) -> tuple[str, ...]:
    normalized = value
    for separator in (",", "+", "&", ";", "|"):
        normalized = normalized.replace(separator, " ")
    names = tuple(
        token
        for token in normalized.split()
        if token not in ("and", "with", "then", "to")
    )
    if not names:
        raise ValueError("empty table selection")
    return names


def _trip_mode_and_selection(value: str) -> tuple[str, str]:
    stripped = value.strip()
    if not stripped:
        raise ValueError("empty table selection")
    lowered = stripped.lower().replace("-", "_")
    aliases = {
        "mode1": TRIP_MODE_TABLE_COUNTER,
        "single_counter": TRIP_MODE_TABLE_COUNTER,
        "table_counter": TRIP_MODE_TABLE_COUNTER,
        "mode2": TRIP_MODE_MULTI_TABLE_COUNTER,
        "multi_counter": TRIP_MODE_MULTI_TABLE_COUNTER,
        "tables_counter": TRIP_MODE_MULTI_TABLE_COUNTER,
        "mode3": TRIP_MODE_TABLE_HOME,
        "single_home": TRIP_MODE_TABLE_HOME,
        "table_home": TRIP_MODE_TABLE_HOME,
        "mode4": TRIP_MODE_MULTI_TABLE_HOME,
        "multi_home": TRIP_MODE_MULTI_TABLE_HOME,
        "tables_home": TRIP_MODE_MULTI_TABLE_HOME,
    }
    for separator in (":", "="):
        if separator in lowered:
            raw_mode, raw_selection = lowered.split(separator, 1)
            mode = aliases.get(raw_mode.strip())
            if mode is None:
                raise ValueError(f"unsupported service mode: {raw_mode.strip()}")
            selection = raw_selection.strip()
            if not selection:
                raise ValueError(f"{mode} requires table selection")
            return mode, selection
    first, _, rest = lowered.partition(" ")
    if first in aliases and rest.strip():
        return aliases[first], rest.strip()
    names = _selection_names(lowered)
    if lowered in ("all", "all_tables", "tables") or len(names) > 1:
        return TRIP_MODE_MULTI_TABLE_COUNTER, lowered
    return TRIP_MODE_TABLE_COUNTER, lowered


def _table_waypoints(
    waypoints: tuple[PatrolWaypoint, ...],
    home_waypoint_name: str,
    counter_waypoint_name: str,
) -> tuple[PatrolWaypoint, ...]:
    indexed_tables: dict[int, PatrolWaypoint] = {}
    for waypoint in waypoints:
        if waypoint.name in (home_waypoint_name, counter_waypoint_name):
            continue
        table_index = _table_index(waypoint.name)
        if table_index is None:
            continue
        if table_index in indexed_tables:
            raise ValueError(f"table waypoint is duplicated: table{table_index}")
        indexed_tables[table_index] = waypoint
    if not indexed_tables:
        raise ValueError("table_counter patrol mode needs at least one table waypoint")
    max_index = max(indexed_tables)
    missing = [index for index in range(1, max_index + 1) if index not in indexed_tables]
    if missing:
        names = ", ".join(f"table{index}" for index in missing)
        raise ValueError(f"table waypoints must be contiguous from table1; missing: {names}")
    return tuple(indexed_tables[index] for index in range(1, max_index + 1))


def _table_index(name: str) -> int | None:
    if name == "table":
        return 1
    if name.startswith("table"):
        suffix = name.removeprefix("table")
    elif name.startswith("t"):
        suffix = name.removeprefix("t")
    else:
        return None
    if not suffix.isdigit():
        return None
    index = int(suffix)
    if index < 1 or index > MAX_TABLE_WAYPOINTS:
        raise ValueError(f"table waypoint index must be 1..{MAX_TABLE_WAYPOINTS}: {name}")
    return index


def _table_aliases(name: str) -> tuple[str, ...]:
    index = _table_index(name)
    if index is None:
        return ()
    aliases = [f"t{index}", f"table{index}"]
    if index == 1:
        aliases.append("table")
    return tuple(dict.fromkeys(aliases))


def _parse_text_waypoint(line_number: int, index: int, parts: list[str]) -> PatrolWaypoint:
    if len(parts) == 2:
        name = f"point_{index + 1}"
        x_token, y_token = parts
        yaw_token = "0.0"
    elif len(parts) == 3:
        if _looks_like_number(parts[0]):
            name = f"point_{index + 1}"
            x_token, y_token, yaw_token = parts
        else:
            name, x_token, y_token = parts
            yaw_token = "0.0"
    elif len(parts) == 4:
        name, x_token, y_token, yaw_token = parts
    else:
        raise ValueError(f"line {line_number}: use 'x y', 'x y yaw_rad', 'name x y', or 'name x y yaw_rad'")
    return PatrolWaypoint(
        name=name,
        x_m=_finite_float(x_token, f"line {line_number} x"),
        y_m=_finite_float(y_token, f"line {line_number} y"),
        yaw_rad=_finite_float(yaw_token, f"line {line_number} yaw_rad"),
    )


def _looks_like_number(value: str) -> bool:
    try:
        float(value)
    except ValueError:
        return False
    return True


def _parse_waypoint(index: int, payload: Any) -> PatrolWaypoint:
    if not isinstance(payload, dict):
        raise ValueError(f"waypoint {index} must be an object")
    name = str(payload.get("name", f"point_{index + 1}")).strip() or f"point_{index + 1}"
    x_m = _number(payload, ("x_m", "x"), f"waypoint {index} x")
    y_m = _number(payload, ("y_m", "y"), f"waypoint {index} y")
    if "yaw_rad" in payload:
        yaw_rad = _finite_float(payload["yaw_rad"], f"waypoint {index} yaw_rad")
    elif "yaw_deg" in payload:
        yaw_rad = _finite_float(payload["yaw_deg"], f"waypoint {index} yaw_deg") * pi / 180.0
    elif "theta" in payload:
        yaw_rad = _finite_float(payload["theta"], f"waypoint {index} theta")
    else:
        yaw_rad = 0.0
    return PatrolWaypoint(name=name, x_m=x_m, y_m=y_m, yaw_rad=yaw_rad)


def _number(payload: dict[str, Any], keys: tuple[str, ...], label: str) -> float:
    for key in keys:
        if key in payload:
            return _finite_float(payload[key], label)
    raise ValueError(f"{label} is required")


def _finite_float(value: Any, label: str) -> float:
    try:
        parsed = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be a number") from exc
    if not isfinite(parsed):
        raise ValueError(f"{label} must be finite")
    return parsed
