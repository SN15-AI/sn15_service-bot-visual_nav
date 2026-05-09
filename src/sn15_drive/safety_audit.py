from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import time
from typing import Any


@dataclass(frozen=True)
class SafetyAuditEvent:
    wall_time_s: float
    event: str
    accepted: bool
    real_hardware: bool
    opened_hardware: bool
    reason: str
    payload: dict[str, Any]


class SafetyAuditLog:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)

    def record(
        self,
        *,
        event: str,
        accepted: bool,
        real_hardware: bool,
        opened_hardware: bool,
        reason: str,
        payload: dict[str, Any] | None = None,
    ) -> None:
        audit_event = SafetyAuditEvent(
            wall_time_s=time(),
            event=event,
            accepted=accepted,
            real_hardware=real_hardware,
            opened_hardware=opened_hardware,
            reason=reason,
            payload=payload or {},
        )
        with self.path.open("a", encoding="utf-8") as file:
            file.write(json.dumps(asdict(audit_event), sort_keys=True) + "\n")


def read_safety_audit(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
