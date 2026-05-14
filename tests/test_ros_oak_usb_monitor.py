from unittest import TestCase

from sn15_bringup.oak_usb_monitor import oak_usb_health, usb_speed_mbps


class OakUsbMonitorCoreTests(TestCase):
    def test_reports_runtime_superspeed_ready(self) -> None:
        ready, reason, detail = oak_usb_health(
            [{"path": "2-1", "id": "03e7:f63b", "speed": "5000", "product": "Luxonis Device"}],
            minimum_runtime_speed_mbps=5000.0,
        )

        self.assertTrue(ready)
        self.assertIn("SuperSpeed", reason)
        self.assertEqual(detail["runtime_devices"][0]["path"], "2-1")

    def test_reports_runtime_high_speed_as_fault(self) -> None:
        ready, reason, detail = oak_usb_health(
            [{"path": "3-7.4", "id": "03e7:f63b", "speed": "480", "product": "Luxonis Device"}],
            minimum_runtime_speed_mbps=5000.0,
        )

        self.assertFalse(ready)
        self.assertIn("below required USB SuperSpeed", reason)
        self.assertEqual(detail["slow_devices"][0]["speed"], "480")

    def test_reports_bootloader_without_runtime_as_not_ready(self) -> None:
        ready, reason, detail = oak_usb_health(
            [{"path": "3-7.4", "id": "03e7:2485", "speed": "480", "product": "Movidius MyriadX"}],
            minimum_runtime_speed_mbps=5000.0,
        )

        self.assertFalse(ready)
        self.assertIn("bootloader", reason)
        self.assertEqual(detail["bootloader_devices"][0]["id"], "03e7:2485")

    def test_usb_speed_mbps_treats_invalid_values_as_zero(self) -> None:
        self.assertEqual(usb_speed_mbps("not-a-number"), 0.0)
