from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .safety_audit import read_safety_audit


@dataclass(frozen=True)
class StageGateResult:
    passed: bool
    reason: str
    matched_event: str | None


def require_successful_stage(audit_log_path: Path, required_event: str) -> StageGateResult:
    events = read_safety_audit(audit_log_path)
    for event in reversed(events):
        if event.get("event") != required_event:
            continue
        if bool(event.get("accepted")) and bool(event.get("real_hardware")) and bool(event.get("opened_hardware")):
            return StageGateResult(passed=True, reason="passed", matched_event=required_event)
        return StageGateResult(
            passed=False,
            reason=f"latest {required_event} event did not complete successfully",
            matched_event=required_event,
        )
    return StageGateResult(
        passed=False,
        reason=f"missing required successful stage: {required_event}",
        matched_event=None,
    )
