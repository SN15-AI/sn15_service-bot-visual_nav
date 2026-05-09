from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.adapter_health import ADAPTER_HEALTH_CONFIRMATION, run_adapter_health_check
from sn15_drive.preflight import DrivePreflightResult
from sn15_drive.safety_audit import SafetyAuditLog, read_safety_audit


class FakeOpenCloseTransport:
    def __init__(self) -> None:
        self.open_count = 0
        self.close_count = 0

    def open(self) -> None:
        self.open_count += 1

    def close(self) -> None:
        self.close_count += 1


class AdapterHealthTests(TestCase):
    def test_dry_run_does_not_open_hardware(self) -> None:
        result = run_adapter_health_check()

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertFalse(result.sent_motor_frames)

    def test_real_hardware_rejects_without_token_before_open(self) -> None:
        transport = FakeOpenCloseTransport()

        result = run_adapter_health_check(
            real_hardware=True,
            real_hardware_confirmation=ADAPTER_HEALTH_CONFIRMATION,
            transport_factory=lambda: transport,
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_rejects_without_confirmation_before_open(self) -> None:
        transport = FakeOpenCloseTransport()

        result = run_adapter_health_check(
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            transport_factory=lambda: transport,
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_rejects_failed_preflight_before_open(self) -> None:
        transport = FakeOpenCloseTransport()

        result = run_adapter_health_check(
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=ADAPTER_HEALTH_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(False, "missing adapter"),
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_opens_and_closes_without_motor_frames(self) -> None:
        transport = FakeOpenCloseTransport()

        result = run_adapter_health_check(
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=ADAPTER_HEALTH_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(True, "passed"),
        )

        self.assertTrue(result.accepted)
        self.assertTrue(result.opened_hardware)
        self.assertFalse(result.sent_motor_frames)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)

    def test_audit_records_adapter_health(self) -> None:
        with TemporaryDirectory() as tmpdir:
            audit_path = Path(tmpdir) / "audit.jsonl"

            result = run_adapter_health_check(audit_log=SafetyAuditLog(audit_path))

            events = read_safety_audit(audit_path)
            self.assertTrue(result.accepted)
            self.assertEqual(events[0]["event"], "adapter_health_dry_run")
            self.assertFalse(events[0]["payload"]["sent_motor_frames"])


def _preflight(passed: bool, reason: str) -> DrivePreflightResult:
    return DrivePreflightResult(
        passed=passed,
        reason=reason,
        adapter_present=passed,
        library_available=passed,
        expected_bitrate=500000,
        expected_channel=0,
        expected_motor_can_ids=("0x601",),
        safe_to_actuate=False,
        notes=(),
    )
