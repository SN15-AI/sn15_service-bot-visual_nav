from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.can_monitor import CAN_MONITOR_CONFIRMATION, run_passive_can_monitor
from sn15_drive.canalyst_transport import CanFrame
from sn15_drive.preflight import DrivePreflightResult
from sn15_drive.safety_audit import SafetyAuditLog, read_safety_audit


class FakeReceiveTransport:
    def __init__(self) -> None:
        self.open_count = 0
        self.close_count = 0
        self.receive_count = 0

    def open(self) -> None:
        self.open_count += 1

    def receive_frames(self) -> list[CanFrame]:
        self.receive_count += 1
        return [CanFrame(can_id=0x581, data=b"\x4b\x41\x60\x00\x37\x00")]

    def close(self) -> None:
        self.close_count += 1


class FakeClock:
    def __init__(self) -> None:
        self.value = 0.0

    def __call__(self) -> float:
        current = self.value
        self.value += 0.05
        return current


class CanMonitorTests(TestCase):
    def test_dry_run_does_not_open_hardware(self) -> None:
        result = run_passive_can_monitor(duration_s=1.0)

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertEqual(result.transmitted_frames, 0)

    def test_real_monitor_receives_without_transmitting(self) -> None:
        transport = FakeReceiveTransport()
        result = run_passive_can_monitor(
            duration_s=0.1,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=CAN_MONITOR_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(True, "passed"),
            sleeper=lambda _: None,
            clock=FakeClock(),
        )

        self.assertTrue(result.accepted)
        self.assertTrue(result.opened_hardware)
        self.assertEqual(result.transmitted_frames, 0)
        self.assertGreaterEqual(len(result.received_frames), 1)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)

    def test_real_monitor_rejects_failed_preflight_before_open(self) -> None:
        transport = FakeReceiveTransport()
        result = run_passive_can_monitor(
            duration_s=0.1,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=CAN_MONITOR_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(False, "missing adapter"),
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_audit_records_monitor(self) -> None:
        with TemporaryDirectory() as tmpdir:
            audit_path = Path(tmpdir) / "audit.jsonl"

            result = run_passive_can_monitor(duration_s=1.0, audit_log=SafetyAuditLog(audit_path))

            events = read_safety_audit(audit_path)
            self.assertTrue(result.accepted)
            self.assertEqual(events[0]["event"], "can_monitor_dry_run")
            self.assertEqual(events[0]["payload"]["transmitted_frames"], 0)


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
