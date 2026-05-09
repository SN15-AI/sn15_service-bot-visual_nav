from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.canalyst_transport import CanFrame
from sn15_drive.distance_motion import DISTANCE_MOTION_CONFIRMATION, ENABLE_DRIVER_CONFIRMATION, run_distance_motion
from sn15_drive.preflight import DrivePreflightResult
from sn15_drive.safety_audit import SafetyAuditLog


class FailingTransport:
    def __init__(self) -> None:
        self.open_count = 0
        self.close_count = 0

    def open(self) -> None:
        self.open_count += 1

    def send_frame(self, frame: CanFrame) -> None:
        raise TimeoutError("write timed out")

    def close(self) -> None:
        self.close_count += 1


class DistanceMotionFailureTests(TestCase):
    def test_real_hardware_transport_failure_is_returned_and_closed(self) -> None:
        transport = FailingTransport()
        with TemporaryDirectory() as tmpdir:
            audit = SafetyAuditLog(Path(tmpdir) / "audit.jsonl")
            audit.record(
                event="limited_motion_real_hardware",
                accepted=True,
                real_hardware=True,
                opened_hardware=True,
                reason="passed",
            )

            result = run_distance_motion(
                distance_m=0.5,
                speed_mps=0.05,
                real_hardware=True,
                arm_token="ARM_SN15_DRIVE",
                real_hardware_confirmation=DISTANCE_MOTION_CONFIRMATION,
                enable_driver=True,
                enable_driver_confirmation=ENABLE_DRIVER_CONFIRMATION,
                transport_factory=lambda: transport,
                preflight=lambda: _preflight(True, "passed"),
                sleeper=lambda _: None,
                audit_log=audit,
            )

        self.assertFalse(result.accepted)
        self.assertIn("TimeoutError", result.reason)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)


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
