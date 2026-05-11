from unittest import TestCase

from sn15_bringup.stereo_sync_core import StampNs, StereoSyncConfig, should_pair


class StereoSyncCoreTests(TestCase):
    def test_pairs_stamps_within_tolerance(self) -> None:
        config = StereoSyncConfig(max_delta_ms=8.0)

        self.assertTrue(should_pair(StampNs(1, 10_000_000), StampNs(1, 17_000_000), config))

    def test_rejects_stamps_outside_tolerance(self) -> None:
        config = StereoSyncConfig(max_delta_ms=8.0)

        self.assertFalse(should_pair(StampNs(1, 10_000_000), StampNs(1, 25_000_000), config))
