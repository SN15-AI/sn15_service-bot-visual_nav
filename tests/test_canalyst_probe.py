from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from sn15_drive.canalyst_probe import probe_canalyst


class CanalystProbeTests(TestCase):
    def test_detects_reference_usb_adapter_without_actuation(self) -> None:
        with TemporaryDirectory() as tmpdir:
            sys_root = Path(tmpdir) / "sys"
            usb = sys_root / "bus" / "usb" / "devices" / "1-1"
            usb.mkdir(parents=True)
            (usb / "idVendor").write_text("04d8", encoding="utf-8")
            (usb / "idProduct").write_text("0053", encoding="utf-8")
            (usb / "product").write_text("CANalyst-II", encoding="utf-8")

            with patch("importlib.util.find_spec", return_value=object()):
                report = probe_canalyst(dev_root=Path(tmpdir) / "dev", sys_root=sys_root)

            self.assertTrue(report.usb_adapter_present)
            self.assertTrue(report.library_available)
            self.assertFalse(report.safe_to_actuate)
            self.assertEqual(report.reference.adapter, "canalystii")
            self.assertEqual(report.reference.bitrate, 500000)
            self.assertEqual(report.reference.channel, 0)
            self.assertEqual(report.reference.motor_can_ids, ("0x601",))
            self.assertFalse(report.reference.socketcan_required)

    def test_reports_missing_library_and_adapter(self) -> None:
        with TemporaryDirectory() as tmpdir:
            with patch("importlib.util.find_spec", return_value=None):
                report = probe_canalyst(dev_root=Path(tmpdir) / "dev", sys_root=Path(tmpdir) / "sys")

            self.assertFalse(report.usb_adapter_present)
            self.assertFalse(report.library_available)
            self.assertIn("not installed", " ".join(report.notes))
