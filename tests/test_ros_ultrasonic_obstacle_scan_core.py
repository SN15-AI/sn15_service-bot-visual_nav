from math import isfinite
from unittest import TestCase

from sn15_bringup.ultrasonic_obstacle_scan_core import (
    DEFAULT_ULTRASONIC_SENSOR_POSES,
    UltrasonicObstacleReading,
    UltrasonicObstacleScanConfig,
    ultrasonic_obstacle_scan_ranges,
)


class UltrasonicObstacleScanCoreTests(TestCase):
    def test_front_close_reading_marks_obstacle_wedge_for_costmap(self) -> None:
        cfg = UltrasonicObstacleScanConfig(front_mark_distance_m=0.45, angle_increment_rad=0.02, mark_half_width_rad=0.08)

        ranges, stats = ultrasonic_obstacle_scan_ranges(
            (UltrasonicObstacleReading("front_center", 0.40, 0.03, 4.0, 0.01),),
            sensor_poses=DEFAULT_ULTRASONIC_SENSOR_POSES,
            config=cfg,
        )

        finite = [value for value in ranges if isfinite(value)]
        self.assertEqual(stats.marked_sensors, ("front_center",))
        self.assertGreaterEqual(len(finite), 7)
        self.assertTrue(all(0.55 <= value <= 0.60 for value in finite))

    def test_clear_front_reading_does_not_project_by_default(self) -> None:
        cfg = UltrasonicObstacleScanConfig(front_mark_distance_m=0.45, clear_range_m=0.90)

        ranges, stats = ultrasonic_obstacle_scan_ranges(
            (UltrasonicObstacleReading("front_center", 0.50, 0.03, 4.0, 0.01),),
            sensor_poses=DEFAULT_ULTRASONIC_SENSOR_POSES,
            config=cfg,
        )

        self.assertEqual(stats.marked, 0)
        self.assertEqual(stats.clearing, 0)
        self.assertFalse(any(isfinite(value) for value in ranges))

    def test_clear_front_reading_can_project_clear_ray_when_enabled(self) -> None:
        cfg = UltrasonicObstacleScanConfig(
            front_mark_distance_m=0.45,
            clear_range_m=0.90,
            project_clear_readings=True,
        )

        ranges, stats = ultrasonic_obstacle_scan_ranges(
            (UltrasonicObstacleReading("front_center", 0.50, 0.03, 4.0, 0.01),),
            sensor_poses=DEFAULT_ULTRASONIC_SENSOR_POSES,
            config=cfg,
        )

        finite = [value for value in ranges if isfinite(value)]
        self.assertEqual(stats.marked, 0)
        self.assertGreater(stats.clearing, 0)
        self.assertTrue(all(value > cfg.front_mark_distance_m for value in finite))

    def test_stale_reading_does_not_mark_or_clear(self) -> None:
        cfg = UltrasonicObstacleScanConfig(stale_timeout_s=0.45)

        ranges, stats = ultrasonic_obstacle_scan_ranges(
            (UltrasonicObstacleReading("front_center", 0.20, 0.03, 4.0, 0.80),),
            sensor_poses=DEFAULT_ULTRASONIC_SENSOR_POSES,
            config=cfg,
        )

        self.assertEqual(stats.stale, 1)
        self.assertEqual(stats.finite_bins, 0)
        self.assertFalse(any(isfinite(value) for value in ranges))
