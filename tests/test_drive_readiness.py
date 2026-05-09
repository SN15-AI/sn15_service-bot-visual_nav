from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.readiness import build_drive_readiness_report, summarize_audit
from sn15_drive.safety_audit import SafetyAuditLog


class DriveReadinessTests(TestCase):
    def test_audit_summary_handles_missing_file(self) -> None:
        with TemporaryDirectory() as tmpdir:
            summary = summarize_audit(Path(tmpdir) / "missing.jsonl")

            self.assertEqual(summary.total_events, 0)
            self.assertIsNone(summary.latest_event)
            self.assertEqual(summary.real_hardware_events, 0)

    def test_audit_summary_counts_real_hardware_events(self) -> None:
        with TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "audit.jsonl"
            log = SafetyAuditLog(path)
            log.record(
                event="dry",
                accepted=True,
                real_hardware=False,
                opened_hardware=False,
                reason="dry",
            )
            log.record(
                event="real",
                accepted=True,
                real_hardware=True,
                opened_hardware=True,
                reason="real",
            )

            summary = summarize_audit(path)

            self.assertEqual(summary.total_events, 2)
            self.assertEqual(summary.real_hardware_events, 1)
            self.assertEqual(summary.opened_hardware_events, 1)
            self.assertEqual(summary.latest_event["event"], "real")

    def test_readiness_report_is_read_only_and_contains_dry_run_frames(self) -> None:
        with TemporaryDirectory() as tmpdir:
            sys_root = Path(tmpdir) / "sys"
            usb = sys_root / "bus" / "usb" / "devices" / "1-1"
            usb.mkdir(parents=True)
            (usb / "idVendor").write_text("04d8", encoding="utf-8")
            (usb / "idProduct").write_text("0053", encoding="utf-8")
            (usb / "product").write_text("CANalyst-II", encoding="utf-8")

            report = build_drive_readiness_report(
                dev_root=Path(tmpdir) / "dev",
                sys_root=sys_root,
                audit_log=Path(tmpdir) / "audit.jsonl",
            )

            self.assertTrue(report.ready_for_zero_bringup)
            self.assertTrue(report.ready_for_limited_motion)
            self.assertFalse(report.safe_to_actuate)
            self.assertFalse(report.zero_bringup_dry_run["opened_hardware"])
            self.assertFalse(report.limited_motion_dry_run["opened_hardware"])
            self.assertEqual(report.zero_bringup_dry_run["frames"][0]["data"], "23ff600300000000")
            self.assertEqual(len(report.limited_motion_dry_run["frames"]), 12)
