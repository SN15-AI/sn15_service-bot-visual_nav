from math import pi
from unittest import TestCase

from sn15_bringup.external_imu_core import GRAVITY_MPS2, WitImuParser


def _packet(packet_type: int, values: tuple[int, int, int, int]) -> bytes:
    payload = bytearray([0x55, packet_type])
    for value in values:
        payload.extend(int(value).to_bytes(2, byteorder="little", signed=True))
    payload.append(sum(payload) & 0xFF)
    return bytes(payload)


class ExternalImuCoreTests(TestCase):
    def test_wit_parser_publishes_after_accel_and_gyro_packets(self) -> None:
        parser = WitImuParser()

        samples = parser.feed(
            _packet(0x51, (0, 0, 2048, 2500))
            + _packet(0x52, (0, 0, 16384, 2500))
        )

        self.assertEqual(len(samples), 1)
        sample = samples[0]
        self.assertAlmostEqual(sample.linear_acceleration_mps2[0], 0.0)
        self.assertAlmostEqual(sample.linear_acceleration_mps2[1], 0.0)
        self.assertAlmostEqual(sample.linear_acceleration_mps2[2], GRAVITY_MPS2, places=5)
        self.assertAlmostEqual(sample.angular_velocity_radps[2], 1000.0 * pi / 180.0, places=5)
        self.assertIsNone(sample.orientation_xyzw)
        self.assertEqual(sample.temperature_c, 25.0)

    def test_wit_parser_adds_orientation_from_angle_packet(self) -> None:
        parser = WitImuParser()

        samples = parser.feed(
            _packet(0x51, (0, 0, 2048, 2500))
            + _packet(0x52, (0, 0, 0, 2500))
            + _packet(0x53, (0, 0, 16384, 2500))
        )

        self.assertEqual(len(samples), 2)
        orientation = samples[-1].orientation_xyzw
        self.assertIsNotNone(orientation)
        assert orientation is not None
        self.assertAlmostEqual(orientation[2], 2**0.5 / 2.0, places=5)
        self.assertAlmostEqual(orientation[3], 2**0.5 / 2.0, places=5)

    def test_wit_parser_rejects_bad_checksum_and_resynchronizes(self) -> None:
        parser = WitImuParser()
        bad = bytearray(_packet(0x51, (1, 2, 3, 4)))
        bad[-1] ^= 0xFF

        samples = parser.feed(bytes(bad) + _packet(0x51, (0, 0, 2048, 2500)) + _packet(0x52, (0, 0, 0, 2500)))

        self.assertEqual(len(samples), 1)
        self.assertEqual(parser.stats.bad_checksums, 1)
