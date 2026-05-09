from unittest import TestCase

from sn15_drive.canalyst_transport import CanFrame
from sn15_drive.preflight import DrivePreflightResult
from sn15_drive.status_query import ENABLED_STATUS_QUERY_CONFIRMATION, STATUS_QUERY_CONFIRMATION, run_status_query, status_query_frames


class FakeQueryTransport:
    def __init__(self) -> None:
        self.open_count = 0
        self.close_count = 0
        self.sent: list[CanFrame] = []
        self.receive_count = 0

    def open(self) -> None:
        self.open_count += 1

    def send_frame(self, frame: CanFrame) -> None:
        self.sent.append(frame)

    def receive_frames(self) -> list[CanFrame]:
        self.receive_count += 1
        return [CanFrame(0x581, bytes((0x4B, 0x41, 0x60, 0x00, 0x37, 0x00)))]

    def close(self) -> None:
        self.close_count += 1


class FailingSendTransport(FakeQueryTransport):
    def send_frame(self, frame: CanFrame) -> None:
        super().send_frame(frame)
        raise TimeoutError("write timed out")


class FakeClock:
    def __init__(self) -> None:
        self.value = 0.0

    def __call__(self) -> float:
        current = self.value
        self.value += 0.1
        return current


class StatusQueryTests(TestCase):
    def test_status_query_frames_are_read_only_sdo_style(self) -> None:
        frames = status_query_frames()

        self.assertEqual(frames[0].data.hex(), "4041600000000000")
        self.assertEqual(frames[1].data.hex(), "4364600100000000")
        self.assertEqual(frames[2].data.hex(), "4364600200000000")

    def test_dry_run_encodes_queries_without_opening_hardware(self) -> None:
        result = run_status_query()

        self.assertTrue(result.accepted)
        self.assertFalse(result.opened_hardware)
        self.assertEqual(len(result.transmitted_frames), 3)

    def test_real_query_sends_queries_and_receives_frames(self) -> None:
        transport = FakeQueryTransport()

        result = run_status_query(
            duration_s=0.2,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=STATUS_QUERY_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(True, "passed"),
            sleeper=lambda _: None,
            clock=FakeClock(),
        )

        self.assertTrue(result.accepted)
        self.assertEqual(transport.open_count, 1)
        self.assertEqual(transport.close_count, 1)
        self.assertEqual(len(transport.sent), 3)
        self.assertGreaterEqual(len(result.received_frames), 3)

    def test_enabled_query_requires_separate_confirmation(self) -> None:
        result = run_status_query(enable_driver=True)

        self.assertFalse(result.accepted)
        self.assertIn("enabled-status-query", result.reason)

    def test_enabled_query_sends_enable_stop_queries_stop_disable(self) -> None:
        transport = FakeQueryTransport()

        result = run_status_query(
            duration_s=0.2,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=STATUS_QUERY_CONFIRMATION,
            enable_driver=True,
            enable_driver_confirmation=ENABLED_STATUS_QUERY_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(True, "passed"),
            sleeper=lambda _: None,
            clock=FakeClock(),
        )

        self.assertTrue(result.accepted)
        self.assertTrue(result.enable_driver)
        self.assertGreater(len(transport.sent), 3)
        sent_hex = [frame.data.hex() for frame in transport.sent]
        self.assertIn("2b4060000f000000", sent_hex)
        self.assertIn("4364600100000000", sent_hex)
        self.assertEqual(sent_hex[-1], "2b40600006000000")

    def test_real_query_rejects_failed_preflight_before_open(self) -> None:
        transport = FakeQueryTransport()

        result = run_status_query(
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=STATUS_QUERY_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(False, "missing adapter"),
        )

        self.assertFalse(result.accepted)
        self.assertEqual(transport.open_count, 0)

    def test_real_query_returns_failure_on_transport_exception(self) -> None:
        transport = FailingSendTransport()

        result = run_status_query(
            duration_s=0.2,
            real_hardware=True,
            arm_token="ARM_SN15_DRIVE",
            real_hardware_confirmation=STATUS_QUERY_CONFIRMATION,
            transport_factory=lambda: transport,
            preflight=lambda: _preflight(True, "passed"),
            sleeper=lambda _: None,
            clock=FakeClock(),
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
