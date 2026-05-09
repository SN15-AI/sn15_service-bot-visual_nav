from unittest import TestCase

from sn15_drive.legacy_roast_smoke import LEGACY_ROAST_CONFIRMATION, run_legacy_roast_smoke
from sn15_drive.preflight import DrivePreflightResult


class FakeLegacyDevice:
    def __init__(self) -> None:
        self.sent: list[tuple[int, object]] = []
        self.stop_calls: list[int] = []

    def send(self, channel: int, messages: object) -> None:
        self.sent.append((channel, messages))

    def stop(self, channel: int) -> None:
        self.stop_calls.append(channel)


class FakeMessage:
    def __init__(self, **kwargs: object) -> None:
        self.kwargs = kwargs


class LegacyRoastSmokeTests(TestCase):
    def test_dry_run_encodes_minimal_sequence(self) -> None:
        result = run_legacy_roast_smoke(left_rpm=10, right_rpm=-10)

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertEqual(result.transmitted_frames[0]["data"], "2b0f200001000000")
        self.assertEqual(result.transmitted_frames[-1]["data"], "2b40600006000000")

    def test_real_hardware_uses_direct_send_with_four_repeated_messages(self) -> None:
        device = FakeLegacyDevice()

        result = run_legacy_roast_smoke(
            left_rpm=10,
            right_rpm=-10,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=LEGACY_ROAST_CONFIRMATION,
            device_factory=lambda: device,
            message_factory=FakeMessage,
            preflight=lambda: _preflight(True, "passed"),
            sleeper=lambda _: None,
        )

        self.assertTrue(result.accepted)
        self.assertTrue(result.opened_hardware)
        self.assertGreater(len(device.sent), 1)
        _, messages = device.sent[0]
        self.assertEqual(len(messages), 4)
        self.assertEqual(device.stop_calls, [0])

    def test_rejects_without_confirmation_before_open(self) -> None:
        device = FakeLegacyDevice()

        result = run_legacy_roast_smoke(
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            device_factory=lambda: device,
            message_factory=FakeMessage,
            preflight=lambda: _preflight(True, "passed"),
        )

        self.assertFalse(result.accepted)
        self.assertEqual(device.sent, [])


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
