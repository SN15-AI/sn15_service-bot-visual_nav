from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.ultrasonic_serial_bridge_core import (
    UltrasonicSerialConfig,
    clamp_range_for_message,
    matches_stuck_all_sensors_default,
    parse_ultrasonic_csv_line,
)


class UltrasonicSerialBridgeCoreTests(TestCase):
    def test_parses_three_csv_ranges(self) -> None:
        config = UltrasonicSerialConfig()

        self.assertEqual(parse_ultrasonic_csv_line("0.41,0.37,0.36\r\n", config=config), (0.41, 0.37, 0.36))

    def test_default_sensor_order_matches_calibrated_robot_mounting(self) -> None:
        config = UltrasonicSerialConfig()

        self.assertEqual(config.sensor_names, ("front_right", "front_center", "front_left"))

    def test_parses_rear_nano_five_csv_ranges(self) -> None:
        config = UltrasonicSerialConfig(sensor_names=("left", "back_left", "middle_back", "back_right", "right"))

        self.assertEqual(
            parse_ultrasonic_csv_line("0.51,0.52,0.53,0.54,0.55\r\n", config=config),
            (0.51, 0.52, 0.53, 0.54, 0.55),
        )

    def test_uses_configured_sensor_count_when_line_has_extra_ranges(self) -> None:
        config = UltrasonicSerialConfig(sensor_names=("back_left", "middle_back", "back_right"))

        self.assertEqual(
            parse_ultrasonic_csv_line("0.51,0.52,0.53,0.54,0.55\r\n", config=config),
            (0.51, 0.52, 0.53),
        )

    def test_rejects_invalid_sensor_names(self) -> None:
        with self.assertRaises(ValueError):
            UltrasonicSerialConfig(sensor_names=()).validate()
        with self.assertRaises(ValueError):
            UltrasonicSerialConfig(sensor_names=("left", "left")).validate()

    def test_rejects_malformed_lines(self) -> None:
        config = UltrasonicSerialConfig()

        self.assertIsNone(parse_ultrasonic_csv_line("", config=config))
        self.assertIsNone(parse_ultrasonic_csv_line("0.41,0.37", config=config))
        self.assertIsNone(parse_ultrasonic_csv_line("0.41,bad,0.36", config=config))
        self.assertIsNone(parse_ultrasonic_csv_line("0.41,nan,0.36", config=config))

    def test_clamps_message_range_to_sensor_limits(self) -> None:
        config = UltrasonicSerialConfig(min_range_m=0.03, max_range_m=4.0)

        self.assertEqual(clamp_range_for_message(0.01, config=config), 0.03)
        self.assertEqual(clamp_range_for_message(4.5, config=config), 4.0)
        self.assertEqual(clamp_range_for_message(0.41, config=config), 0.41)

    def test_matches_stuck_all_sensors_default_only_when_all_values_match(self) -> None:
        self.assertTrue(
            matches_stuck_all_sensors_default((0.50, 0.50, 0.50), target_m=0.50, tolerance_m=0.005)
        )
        self.assertTrue(
            matches_stuck_all_sensors_default((0.496, 0.500, 0.504), target_m=0.50, tolerance_m=0.005)
        )
        self.assertFalse(
            matches_stuck_all_sensors_default((0.50, 0.62, 0.50), target_m=0.50, tolerance_m=0.005)
        )
        self.assertFalse(matches_stuck_all_sensors_default((0.50,), target_m=0.50, tolerance_m=0.005))
        self.assertFalse(
            matches_stuck_all_sensors_default((0.50, 0.50, 0.50), target_m=0.0, tolerance_m=0.005)
        )
