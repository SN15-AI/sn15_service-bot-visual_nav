from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from .hardware_bringup import run_zero_velocity_bringup
from .limited_motion import run_limited_motion
from .preflight import DrivePreflightResult, run_drive_preflight
from .safety_audit import read_safety_audit


@dataclass(frozen=True)
class AuditSummary:
    path: str
    total_events: int
    latest_event: dict[str, Any] | None
    real_hardware_events: int
    opened_hardware_events: int


@dataclass(frozen=True)
class DriveReadinessReport:
    ready_for_zero_bringup: bool
    ready_for_limited_motion: bool
    safe_to_actuate: bool
    reason: str
    preflight: DrivePreflightResult
    zero_bringup_dry_run: dict[str, Any]
    limited_motion_dry_run: dict[str, Any]
    audit: AuditSummary


def build_drive_readiness_report(
    *,
    dev_root: Path = Path("/dev"),
    sys_root: Path = Path("/sys"),
    audit_log: Path = Path("data/runs/drive_safety_audit.jsonl"),
    dry_run_linear_mps: float = 0.02,
    dry_run_duration_s: float = 0.1,
) -> DriveReadinessReport:
    preflight = run_drive_preflight(dev_root=dev_root, sys_root=sys_root)
    zero = run_zero_velocity_bringup()
    limited = run_limited_motion(
        linear_mps=dry_run_linear_mps,
        angular_radps=0.0,
        duration_s=dry_run_duration_s,
    )
    audit = summarize_audit(audit_log)
    ready = preflight.passed and zero.accepted and limited.accepted
    reasons = []
    if not preflight.passed:
        reasons.append(preflight.reason)
    if not zero.accepted:
        reasons.append(f"zero dry-run failed: {zero.reason}")
    if not limited.accepted:
        reasons.append(f"limited-motion dry-run failed: {limited.reason}")
    return DriveReadinessReport(
        ready_for_zero_bringup=ready,
        ready_for_limited_motion=ready,
        safe_to_actuate=False,
        reason="passed read-only readiness checks" if ready else "; ".join(reasons),
        preflight=preflight,
        zero_bringup_dry_run=asdict(zero),
        limited_motion_dry_run=asdict(limited),
        audit=audit,
    )


def summarize_audit(path: Path) -> AuditSummary:
    events = read_safety_audit(path)
    return AuditSummary(
        path=str(path),
        total_events=len(events),
        latest_event=events[-1] if events else None,
        real_hardware_events=sum(1 for event in events if bool(event.get("real_hardware"))),
        opened_hardware_events=sum(1 for event in events if bool(event.get("opened_hardware"))),
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Read-only drive readiness report.")
    parser.add_argument("--dev-root", type=Path, default=Path("/dev"))
    parser.add_argument("--sys-root", type=Path, default=Path("/sys"))
    parser.add_argument("--audit-log", type=Path, default=Path("data/runs/drive_safety_audit.jsonl"))
    parser.add_argument("--dry-run-linear", type=float, default=0.02)
    parser.add_argument("--dry-run-duration", type=float, default=0.1)
    args = parser.parse_args(argv)

    report = build_drive_readiness_report(
        dev_root=args.dev_root,
        sys_root=args.sys_root,
        audit_log=args.audit_log,
        dry_run_linear_mps=args.dry_run_linear,
        dry_run_duration_s=args.dry_run_duration,
    )
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0 if report.ready_for_zero_bringup and report.ready_for_limited_motion else 2


if __name__ == "__main__":
    raise SystemExit(main())
