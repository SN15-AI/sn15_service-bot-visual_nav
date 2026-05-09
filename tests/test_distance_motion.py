from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.canalyst_transport import CanFrame
from sn15_drive.distance_motion import DISTANCE_MOTION_CONFIRMATION, ENABLE_DRIVER_CONFIRMATION, run_distance_motion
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


class DistanceMotionTests(TestCase):
    def test_dry_run_encodes_zero_command_zero(self) -> None:
        result = run_distance_motion(distance_m=1.0, speed_mps=0.05)

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertEqual(result.duration_s, 20.0)
        self.assertEqual(len(result.frames), 12)
        self.assertEqual(result.frames[0]["data"], "23ff600300000000")
        self.assertEqual(result.frames[-1]["data"], "23ff600300000000")

    def test_enabled_dry_run_includes_enable_and_disable_frames(self) -> None:
        result = run_distance_motion(
            distance_m=0.05,
            speed_mps=0.05,
            enable_driver=True,
            enable_driver_confirmation=ENABLE_DRIVER_CONFIRMATION,
        )

        self.assertTrue(result.accepted)
        self.assertTrue(result.enable_driver)
        self.assertEqual(result.frames[0]["data"], "2b0f200001000000")
        self.assertEqual(result.frames[12]["data"], "2b40600007000000")
        self.assertEqual(result.frames[-1]["data"], "2b40600006000000")

    def test_enable_driver_requires_separate_confirmation(self) -> None:
        result = run_distance_motion(distance_m=0.05, speed_mps=0.05, enable_driver=True)

        self.assertFalse(result.accepted)
        self.assertIn("enable-driver", result.reason)

    def test_rejects_distance_over_one_meter(self) -> None:
        result = run_distance_motion(distance_m=1.01, speed_mps=0.05)

        self.assertFalse(result.accepted)
        self.assertIn("distance", result.reason)

    def test_real_hardware_requires_prior_limited_motion_stage(self) -> None:
        transport = FakeOpenableTransport()
        with TemporaryDirectory() as tmpdir:
            audit = SafetyAuditLog(Path(tmpdir) / "audit.jsonl")

            result = run_distance_motion(
                distance_m=1.0,
                speed_mps=0.05,
                real_hardware=True,
                arm_token="ARM_SN15_DRIVE",
                real_hardware_confirmation=DISTANCE_MOTION_CONFIRMATION,
                transport_factory=lambda: transport,
                preflight=lambda: _preflight(True, "passed"),
                sleeper=lambda _: None,
                audit_log=audit,
            )

        self.assertFalse(result.accepted)
        self.assertIn("stage gate", result.reason)
        self.assertEqual(transport.open_count, 0)

    def test_real_hardware_opens_sends_sequence_and_closes(self) -> None:
        transport = FakeOpenableTransport()
        with TemporaryDirectory() as tmpdir:
            audit = _audit_with_successful_limited_motion(Path(tmpdir) / "audit.jsonl")

            result = run_distance_motion(
                distance_m=1.0,
                speed_mps=0.05,
                real_hardware=True,
                arm_token="ARM_SN15_DRIVE",
                real_hardware_confirmation=DISTANCE_MOTION_CONFIRMATION,
                transport_factory=lambda: transport,
                preflight=lambda: _preflight(True, "passed"),
                sleeper=lambda _: None,
                audit_log=audit,
            )

        self.assertTrue(result.accepted)
        self.assertTrue(result.opened_hardware)
        self.assertEqual(result.duration_s, 20.0)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)
        self.assertEqual(len(transport.frames), 12)
        self.assertEqual(transport.frames[0].data.hex(), "23ff600300000000")
        self.assertEqual(transport.frames[-1].data.hex(), "23ff600300000000")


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


def _audit_with_successful_limited_motion(path: Path) -> SafetyAuditLog:
    audit = SafetyAuditLog(path)
    audit.record(
        event="limited_motion_real_hardware",
        accepted=True,
        real_hardware=True,
        opened_hardware=True,
        reason="passed",
    )
    return audit
