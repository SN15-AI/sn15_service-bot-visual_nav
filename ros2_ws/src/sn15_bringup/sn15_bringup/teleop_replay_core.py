from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
from time import time
from typing import Any


SESSION_FORMAT = "sn15_teleop_replay_v1"
VALID_LABELS = frozenset({"forward", "back", "left", "right", "stop", "stopped"})


@dataclass(frozen=True)
class TeleopReplayEvent:
    time_s: float
    label: str
    linear_x_mps: float
    angular_z_radps: float
    active: bool

    def service_label(self) -> str:
        if not self.active or self.label == "stopped":
            return "stop"
        if self.label not in VALID_LABELS:
            raise ValueError(f"unsupported teleop label: {self.label}")
        return self.label


@dataclass(frozen=True)
class TeleopReplaySession:
    events: tuple[TeleopReplayEvent, ...]
    source_topic: str
    created_wall_time_s: float

    def to_dict(self) -> dict[str, object]:
        return {
            "format": SESSION_FORMAT,
            "created_wall_time_s": self.created_wall_time_s,
            "source_topic": self.source_topic,
            "events": [asdict(event) for event in self.events],
        }


def event_from_teleop_state(data: str, *, first_wall_time_s: float | None, wall_time_s: float) -> TeleopReplayEvent:
    payload = json.loads(data)
    label = str(payload.get("label", "stopped"))
    active = bool(payload.get("active", False))
    if label not in VALID_LABELS:
        raise ValueError(f"unsupported teleop state label: {label}")
    start_s = wall_time_s if first_wall_time_s is None else first_wall_time_s
    return TeleopReplayEvent(
        time_s=max(0.0, wall_time_s - start_s),
        label=label,
        linear_x_mps=float(payload.get("linear_x_mps", 0.0)),
        angular_z_radps=float(payload.get("angular_z_radps", 0.0)),
        active=active,
    )


def event_from_twist(linear_x_mps: float, angular_z_radps: float, *, first_wall_time_s: float | None, wall_time_s: float) -> TeleopReplayEvent:
    start_s = wall_time_s if first_wall_time_s is None else first_wall_time_s
    label = label_from_twist(linear_x_mps, angular_z_radps)
    return TeleopReplayEvent(
        time_s=max(0.0, wall_time_s - start_s),
        label=label,
        linear_x_mps=float(linear_x_mps),
        angular_z_radps=float(angular_z_radps),
        active=label != "stopped",
    )


def label_from_twist(linear_x_mps: float, angular_z_radps: float) -> str:
    if abs(linear_x_mps) >= abs(angular_z_radps):
        if linear_x_mps > 0.0:
            return "forward"
        if linear_x_mps < 0.0:
            return "back"
    if angular_z_radps > 0.0:
        return "left"
    if angular_z_radps < 0.0:
        return "right"
    return "stopped"


def coalesce_events(events: list[TeleopReplayEvent], *, min_interval_s: float = 0.02) -> tuple[TeleopReplayEvent, ...]:
    if min_interval_s < 0.0:
        raise ValueError("min_interval_s must be non-negative")
    coalesced: list[TeleopReplayEvent] = []
    for event in events:
        if event.time_s < 0.0:
            raise ValueError("event time_s must be non-negative")
        if coalesced and event.time_s < coalesced[-1].time_s:
            raise ValueError("events must be monotonic")
        if (
            coalesced
            and event.label == coalesced[-1].label
            and event.active == coalesced[-1].active
            and abs(event.linear_x_mps - coalesced[-1].linear_x_mps) < 1e-9
            and abs(event.angular_z_radps - coalesced[-1].angular_z_radps) < 1e-9
            and event.time_s - coalesced[-1].time_s < min_interval_s
        ):
            continue
        coalesced.append(event)
    return tuple(coalesced)


def save_session(path: str | Path, session: TeleopReplaySession) -> Path:
    output = Path(path).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(session.to_dict(), indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return output


def load_session(path: str | Path) -> TeleopReplaySession:
    payload: dict[str, Any] = json.loads(Path(path).expanduser().read_text(encoding="utf-8"))
    if payload.get("format") != SESSION_FORMAT:
        raise ValueError(f"unsupported teleop replay format: {payload.get('format')}")
    events = tuple(_event_from_dict(item) for item in payload.get("events", []))
    validate_events(events)
    return TeleopReplaySession(
        events=events,
        source_topic=str(payload.get("source_topic", "")),
        created_wall_time_s=float(payload.get("created_wall_time_s", time())),
    )


def validate_events(events: tuple[TeleopReplayEvent, ...]) -> None:
    previous_s = -1.0
    for event in events:
        if event.time_s < previous_s:
            raise ValueError("teleop replay events must be sorted by time_s")
        if event.label not in VALID_LABELS:
            raise ValueError(f"unsupported teleop label: {event.label}")
        previous_s = event.time_s


def _event_from_dict(payload: dict[str, Any]) -> TeleopReplayEvent:
    return TeleopReplayEvent(
        time_s=float(payload["time_s"]),
        label=str(payload["label"]),
        linear_x_mps=float(payload.get("linear_x_mps", 0.0)),
        angular_z_radps=float(payload.get("angular_z_radps", 0.0)),
        active=bool(payload.get("active", False)),
    )
