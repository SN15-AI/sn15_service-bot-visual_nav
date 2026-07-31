import math
import unittest

from sn15_bringup.scan_self_filter_core import ScanSelfFilterConfig, filter_self_scan


class ScanSelfFilterCoreTests(unittest.TestCase):
    def test_masks_rplidar_side_self_return_in_base_frame(self) -> None:
        config = ScanSelfFilterConfig(
            sensor_x_m=0.205,
            sensor_y_m=0.0,
            sensor_yaw_rad=3.19,
            mask_front_m=0.25,
            mask_rear_m=0.12,
            mask_half_width_m=0.48,
        )

        # This matches the observed raw self return near 0.43 m at about +82 deg
        # in the laser frame, which transforms beside the robot in base_link.
        ranges, stats = filter_self_scan(
            [0.43],
            angle_min_rad=math.radians(82.0),
            angle_increment_rad=0.0,
            config=config,
        )

        self.assertTrue(math.isinf(ranges[0]))
        self.assertEqual(stats.masked_count, 1)

    def test_keeps_real_front_obstacle_outside_self_mask(self) -> None:
        config = ScanSelfFilterConfig(
            sensor_x_m=0.205,
            sensor_y_m=0.0,
            sensor_yaw_rad=3.19,
            mask_front_m=0.25,
            mask_rear_m=0.12,
            mask_half_width_m=0.48,
        )

        ranges, stats = filter_self_scan(
            [0.80],
            angle_min_rad=math.radians(180.0),
            angle_increment_rad=0.0,
            config=config,
        )

        self.assertEqual(ranges[0], 0.80)
        self.assertEqual(stats.masked_count, 0)


if __name__ == "__main__":
    unittest.main()
