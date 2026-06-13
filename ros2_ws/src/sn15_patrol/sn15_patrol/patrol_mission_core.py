from __future__ import annotations

from dataclasses import dataclass
import json
from math import cos, isfinite, pi, sin
from pathlib import Path
from typing import Any


PATROL_CONFIRM = "SN15_PATROL"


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
    goal_timeout_s: float = 0.0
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
        if self.goal_timeout_s < 0.0:
            raise ValueError("goal_timeout_s must be non-negative")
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


def parse_patrol_route(payload: dict[str, Any], default_frame_id: str = "map", default_loop: bool = True) -> PatrolRoute:
    if not isinstance(payload, dict):
        raise ValueError("patrol file must contain a JSON object")
    frame_id = str(payload.get("frame_id", default_frame_id)).strip()
    if not frame_id:
        raise ValueError("frame_id must not be empty")
    loop = bool(payload.get("loop", default_loop))
    raw_waypoints = payload.get("waypoints")
    if not isinstance(raw_waypoints, list):
        raise ValueError("waypoints must be a list")
    waypoints = tuple(_parse_waypoint(index, item) for index, item in enumerate(raw_waypoints))
    if len(waypoints) < 2:
        raise ValueError("patrol needs at least two waypoints")
    return PatrolRoute(frame_id=frame_id, loop=loop, waypoints=waypoints)


def parse_patrol_text(text: str, default_frame_id: str = "map", default_loop: bool = True) -> PatrolRoute:
    waypoints: list[PatrolWaypoint] = []
    frame_id = default_frame_id
    loop = default_loop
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
        parts = [part.strip() for part in line.replace(",", " ").split() if part.strip()]
        waypoints.append(_parse_text_waypoint(line_number, len(waypoints), parts))
    if len(waypoints) < 2:
        raise ValueError("patrol needs at least two waypoints")
    return PatrolRoute(frame_id=frame_id, loop=loop, waypoints=tuple(waypoints))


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
