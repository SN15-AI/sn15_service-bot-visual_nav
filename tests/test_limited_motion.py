from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.canalyst_transport import CanFrame
from sn15_drive.limited_motion import (
    LIMITED_MOTION_CONFIRMATION,
    run_limited_motion,
)
from sn15_drive.preflight import DrivePreflightResult
from sn15_drive.safety_audit import SafetyAuditLog


class FakeOpenableTransport:
    def __init__(self) -> None:
        self.open_count = 0
        self.close_count = 0
        self.frames: list[CanFrame] = []

    def open(self) -> None:
        self.open_count += 1

    def send_frame(self, frame: CanFrame) -> None:
        self.frames.append(frame)

    def close(self) -> None:
        self.close_count += 1


class LimitedMotionTests(TestCase):
    def test_dry_run_encodes_zero_command_zero_sequence(self) -> None:
        result = run_limited_motion(linear_mps=0.05, angular_radps=0.0, duration_s=0.1)

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertEqual(len(result.frames), 12)
        self.assertEqual(result.frames[0]["data"], "23ff600300000000")
        self.assertEqual(result.frames[-1]["data"], "23ff600300000000")

    def test_rejects_oversized_command_before_opening_hardware(self) -> None:
        transport = FakeOpenableTransport()

        result = run_limited_motion(
            linear_mps=0.2,
            angular_radps=0.0,
            duration_s=0.1,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=LIMITED_MOTION_CONFIRMATION,
            transport_factory=lambda: transport,
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)
        self.assertEqual(transport.frames, [])

    def test_rejects_bad_duration_before_opening_hardware(self) -> None:
        transport = FakeOpenableTransport()

        result = run_limited_motion(
            linear_mps=0.02,
            angular_radps=0.0,
            duration_s=2.0,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=LIMITED_MOTION_CONFIRMATION,
            transport_factory=lambda: transport,
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_requires_confirmation_before_opening(self) -> None:
        transport = FakeOpenableTransport()

        result = run_limited_motion(
            linear_mps=0.02,
            angular_radps=0.0,
            duration_s=0.1,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            transport_factory=lambda: transport,
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_sequence_opens_sends_and_closes(self) -> None:
        transport = FakeOpenableTransport()
        with TemporaryDirectory() as tmpdir:
            audit = _audit_with_successful_zero_bringup(Path(tmpdir) / "audit.jsonl")

            result = run_limited_motion(
                linear_mps=0.02,
                angular_radps=0.0,
                duration_s=0.1,
                real_hardware=True,
                arm_token="ARM_SN15_DRIVE",
                real_hardware_confirmation=LIMITED_MOTION_CONFIRMATION,
                transport_factory=lambda: transport,
                preflight=_passing_preflight,
                sleeper=lambda _: None,
                audit_log=audit,
            )

        self.assertTrue(result.accepted)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)
        self.assertEqual(len(transport.frames), 12)
        self.assertEqual(transport.frames[0].data.hex(), "23ff600300000000")
        self.assertEqual(transport.frames[-1].data.hex(), "23ff600300000000")

    def test_real_hardware_rejects_failed_preflight_before_opening(self) -> None:
        transport = FakeOpenableTransport()
        with TemporaryDirectory() as tmpdir:
            audit = _audit_with_successful_zero_bringup(Path(tmpdir) / "audit.jsonl")

            result = run_limited_motion(
                linear_mps=0.02,
                angular_radps=0.0,
                duration_s=0.1,
                real_hardware=True,
                arm_token="ARM_SN15_DRIVE",
                real_hardware_confirmation=LIMITED_MOTION_CONFIRMATION,
                transport_factory=lambda: transport,
                preflight=lambda: _preflight(False, "missing adapter"),
                sleeper=lambda _: None,
                audit_log=audit,
            )

        self.assertFalse(result.accepted)
        self.assertIn("preflight", result.reason)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_rejects_without_audit_log_before_opening(self) -> None:
        transport = FakeOpenableTransport()

        result = run_limited_motion(
            linear_mps=0.02,
            angular_radps=0.0,
            duration_s=0.1,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=LIMITED_MOTION_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=_passing_preflight,
            sleeper=lambda _: None,
        )

        self.assertFalse(result.accepted)
        self.assertIn("audit", result.reason)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_rejects_missing_zero_bringup_stage_before_opening(self) -> None:
        transport = FakeOpenableTransport()
        with TemporaryDirectory() as tmpdir:
            audit = SafetyAuditLog(Path(tmpdir) / "audit.jsonl")

            result = run_limited_motion(
                linear_mps=0.02,
                angular_radps=0.0,
                duration_s=0.1,
                real_hardware=True,
                arm_token="ARM_SN15_DRIVE",
                real_hardware_confirmation=LIMITED_MOTION_CONFIRMATION,
                transport_factory=lambda: transport,
                preflight=_passing_preflight,
                sleeper=lambda _: None,
                audit_log=audit,
            )

        self.assertFalse(result.accepted)
        self.assertIn("stage gate", result.reason)
        self.assertEqual(transport.open_count, 0)


def _passing_preflight() -> DrivePreflightResult:
    return _preflight(True, "passed")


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


def _audit_with_successful_zero_bringup(path: Path) -> SafetyAuditLog:
    audit = SafetyAuditLog(path)
    audit.record(
        event="zero_bringup_real_hardware",
        accepted=True,
        real_hardware=True,
        opened_hardware=True,
        reason="passed",
    )
    return audit
