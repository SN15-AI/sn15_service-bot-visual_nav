from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path
from time import time

from .interface_types import DriveCommandResult


@dataclass(frozen=True)
class DriveJournalEvent:
    wall_time_s: float
    event: str
    result: DriveCommandResult | None
    detail: str


class DriveJournal:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)

    def record(self, event: str, result: DriveCommandResult | None = None, detail: str = "") -> None:
        journal_event = DriveJournalEvent(
            wall_time_s=time(),
            event=event,
            result=result,
            detail=detail,
        )
        with self.path.open("a", encoding="utf-8") as file:
            file.write(json.dumps(asdict(journal_event), sort_keys=True) + "\n")


def read_journal(path: Path) -> list[dict[str, object]]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]

