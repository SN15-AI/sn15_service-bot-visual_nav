from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.safety_audit import SafetyAuditLog
from sn15_drive.stage_gates import require_successful_stage


class StageGateTests(TestCase):
    def test_fails_when_event_is_missing(self) -> None:
        with TemporaryDirectory() as tmpdir:
            result = require_successful_stage(Path(tmpdir) / "audit.jsonl", "adapter_health_real_hardware")

            self.assertFalse(result.passed)
            self.assertIn("missing", result.reason)

    def test_fails_when_latest_matching_event_was_rejected(self) -> None:
        with TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "audit.jsonl"
            log = SafetyAuditLog(path)
            log.record(
                event="adapter_health_real_hardware",
                accepted=True,
                real_hardware=True,
                opened_hardware=True,
                reason="passed",
            )
            log.record(
                event="adapter_health_real_hardware",
                accepted=False,
                real_hardware=True,
                opened_hardware=False,
                reason="failed",
            )

            result = require_successful_stage(path, "adapter_health_real_hardware")

            self.assertFalse(result.passed)
            self.assertIn("did not complete", result.reason)

    def test_passes_when_latest_matching_event_succeeded(self) -> None:
        with TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "audit.jsonl"
            SafetyAuditLog(path).record(
                event="adapter_health_real_hardware",
                accepted=True,
                real_hardware=True,
                opened_hardware=True,
                reason="passed",
            )

            result = require_successful_stage(path, "adapter_health_real_hardware")

            self.assertTrue(result.passed)
            self.assertEqual(result.matched_event, "adapter_health_real_hardware")
