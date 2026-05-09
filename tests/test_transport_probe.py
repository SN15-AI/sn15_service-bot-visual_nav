from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_drive.transport_probe import probe_transports


class TransportProbeTests(TestCase):
    def test_detects_fake_usb_serial_device(self) -> None:
        with TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            dev_root = root / "dev"
            sys_root = root / "sys"
            dev_root.mkdir()
            (dev_root / "ttyUSB0").touch()
            tty = sys_root / "class" / "tty" / "ttyUSB0"
            usb = sys_root / "devices" / "usb1" / "1-1"
            tty.mkdir(parents=True)
            usb.mkdir(parents=True)
            (tty / "device").symlink_to(usb)
            (usb / "idVendor").write_text("10c4", encoding="utf-8")
            (usb / "idProduct").write_text("ea60", encoding="utf-8")
            (usb / "product").write_text("CP210x UART Bridge", encoding="utf-8")

            report = probe_transports(dev_root=dev_root, sys_root=sys_root)

            self.assertFalse(report.safe_to_actuate)
            self.assertEqual(len(report.serial_ports), 1)
            self.assertEqual(report.serial_ports[0].likely_role, "usb_uart_candidate")

    def test_detects_raw_usb_can_candidate_without_tty(self) -> None:
        with TemporaryDirectory() as tmpdir:
            sys_root = Path(tmpdir) / "sys"
            usb = sys_root / "bus" / "usb" / "devices" / "1-1"
            usb.mkdir(parents=True)
            (usb / "idVendor").write_text("04d8", encoding="utf-8")
            (usb / "idProduct").write_text("0053", encoding="utf-8")
            (usb / "product").write_text("CANalyst-II", encoding="utf-8")
            (usb / "speed").write_text("12", encoding="utf-8")

            report = probe_transports(dev_root=Path(tmpdir) / "dev", sys_root=sys_root)

            self.assertEqual(report.usb_devices[0].likely_role, "canalystii_adapter")
            self.assertIn("CANalyst-II USB adapter present", " ".join(report.notes))

    def test_detects_fake_can_interface(self) -> None:
        with TemporaryDirectory() as tmpdir:
            sys_root = Path(tmpdir) / "sys"
            can0 = sys_root / "class" / "net" / "can0"
            can0.mkdir(parents=True)
            (can0 / "operstate").write_text("down", encoding="utf-8")
            (can0 / "mtu").write_text("16", encoding="utf-8")

            report = probe_transports(dev_root=Path(tmpdir) / "dev", sys_root=sys_root)

            self.assertEqual(len(report.can_interfaces), 1)
            self.assertEqual(report.can_interfaces[0].likely_role, "socketcan")
