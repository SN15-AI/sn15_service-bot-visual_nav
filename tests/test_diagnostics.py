from unittest import TestCase
from unittest.mock import patch

from sn15_diagnostics.system import check_usb_bus


class DiagnosticsTests(TestCase):
    @patch("sn15_diagnostics.system.Path.exists", return_value=False)
    def test_usb_bus_missing_is_reported(self, _exists) -> None:
        result = check_usb_bus()

        self.assertFalse(result.ok)
        self.assertEqual(result.name, "usb_bus")
