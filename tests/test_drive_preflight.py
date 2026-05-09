from unittest import TestCase

from sn15_drive.canalyst_probe import CanalystProbeReport, CanalystReference
from sn15_drive.preflight import run_drive_preflight


def _report(*, adapter: bool, library: bool) -> CanalystProbeReport:
    return CanalystProbeReport(
        reference=CanalystReference(
            adapter="canalystii",
            usb_vid="04d8",
            usb_pid="0053",
            bitrate=500000,
            channel=0,
            motor_can_ids=("0x601",),
            socketcan_required=False,
            source="test",
        ),
        library_available=library,
        usb_adapter_present=adapter,
        matching_usb_devices=[],
        safe_to_actuate=False,
        notes=("test probe",),
    )


class DrivePreflightTests(TestCase):
    def test_passes_when_adapter_and_library_are_visible(self) -> None:
        result = run_drive_preflight(probe_report=_report(adapter=True, library=True))

        self.assertTrue(result.passed)
        self.assertEqual(result.expected_bitrate, 500000)
        self.assertEqual(result.expected_channel, 0)
        self.assertEqual(result.expected_motor_can_ids, ("0x601",))
        self.assertFalse(result.safe_to_actuate)

    def test_fails_when_adapter_missing(self) -> None:
        result = run_drive_preflight(probe_report=_report(adapter=False, library=True))

        self.assertFalse(result.passed)
        self.assertIn("adapter", result.reason)

    def test_fails_when_library_missing(self) -> None:
        result = run_drive_preflight(probe_report=_report(adapter=True, library=False))

        self.assertFalse(result.passed)
        self.assertIn("canalystii", result.reason)
