from unittest import TestCase

from sn15_drive.canalyst_transport import CanFrame
from sn15_drive.preflight import DrivePreflightResult
from sn15_drive.roast_compatible_motion import ROAST_COMPAT_CONFIRMATION, run_roast_compatible_motion


class FakeTransport:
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


class RoastCompatibleMotionTests(TestCase):
    def test_dry_run_uses_roast_rpm_semantics(self) -> None:
        result = run_roast_compatible_motion(distance_m=0.5, speed_mps=0.05)

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertEqual(result.duration_s, 10.0)
        self.assertEqual(result.left_rpm, 9)
        self.assertEqual(result.right_rpm, -9)
        self.assertEqual(result.frames[0]["data"], "2b0f200001000000")
        self.assertEqual(result.frames[-1]["data"], "2b40600006000000")

    def test_rejects_without_confirmation(self) -> None:
        result = run_roast_compatible_motion(
            distance_m=0.5,
            speed_mps=0.05,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
        )

        self.assertFalse(result.accepted)
        self.assertIn("confirmation", result.reason)

    def test_real_hardware_path_sends_repeated_frames(self) -> None:
        transport = FakeTransport()

        result = run_roast_compatible_motion(
            distance_m=0.5,
            speed_mps=0.05,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=ROAST_COMPAT_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(True, "passed"),
            sleeper=lambda _: None,
        )

        self.assertTrue(result.accepted)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)
        self.assertGreater(len(transport.frames), 10)
        self.assertEqual(transport.frames[0].data.hex(), "2b0f200001000000")
        self.assertEqual(transport.frames[-1].data.hex(), "2b40600006000000")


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
