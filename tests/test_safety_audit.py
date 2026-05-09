from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.hardware_bringup import REAL_HARDWARE_CONFIRMATION, run_zero_velocity_bringup
from sn15_drive.limited_motion import run_limited_motion
from sn15_drive.safety_audit import SafetyAuditLog, read_safety_audit


class SafetyAuditTests(TestCase):
    def test_zero_bringup_dry_run_writes_audit_event(self) -> None:
        with TemporaryDirectory() as tmpdir:
            audit_path = Path(tmpdir) / "audit.jsonl"

            result = run_zero_velocity_bringup(audit_log=SafetyAuditLog(audit_path))

            events = read_safety_audit(audit_path)
            self.assertTrue(result.accepted)
            self.assertEqual(len(events), 1)
            self.assertEqual(events[0]["event"], "zero_bringup_dry_run")
            self.assertFalse(events[0]["opened_hardware"])
            self.assertEqual(events[0]["payload"]["frames"][0]["data"], "23ff600300000000")

    def test_zero_bringup_rejection_writes_audit_event(self) -> None:
        with TemporaryDirectory() as tmpdir:
            audit_path = Path(tmpdir) / "audit.jsonl"

            result = run_zero_velocity_bringup(
                real_hardware=True,
                real_hardware_confirmation=REAL_HARDWARE_CONFIRMATION,
                audit_log=SafetyAuditLog(audit_path),
            )

            events = read_safety_audit(audit_path)
            self.assertFalse(result.accepted)
            self.assertEqual(events[0]["event"], "zero_bringup_rejected")
            self.assertFalse(events[0]["opened_hardware"])

    def test_limited_motion_dry_run_writes_audit_event(self) -> None:
        with TemporaryDirectory() as tmpdir:
            audit_path = Path(tmpdir) / "audit.jsonl"

            result = run_limited_motion(
                linear_mps=0.02,
                angular_radps=0.0,
                duration_s=0.1,
                audit_log=SafetyAuditLog(audit_path),
            )

            events = read_safety_audit(audit_path)
            self.assertTrue(result.accepted)
            self.assertEqual(events[0]["event"], "limited_motion_dry_run")
            self.assertEqual(len(events[0]["payload"]["frames"]), 12)
            self.assertFalse(events[0]["opened_hardware"])

    def test_limited_motion_rejection_writes_audit_event(self) -> None:
        with TemporaryDirectory() as tmpdir:
            audit_path = Path(tmpdir) / "audit.jsonl"

            result = run_limited_motion(
                linear_mps=1.0,
                angular_radps=0.0,
                duration_s=0.1,
                audit_log=SafetyAuditLog(audit_path),
            )

            events = read_safety_audit(audit_path)
            self.assertFalse(result.accepted)
            self.assertEqual(events[0]["event"], "limited_motion_rejected")
            self.assertFalse(events[0]["opened_hardware"])
