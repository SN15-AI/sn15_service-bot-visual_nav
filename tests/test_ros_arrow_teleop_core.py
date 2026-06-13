from unittest import TestCase

from sn15_bringup.arrow_teleop_core import (
    ALT_ARROW_DOWN,
    ALT_ARROW_LEFT,
    ALT_ARROW_RIGHT,
    ALT_ARROW_UP,
    ARROW_DOWN,
    ARROW_LEFT,
    ARROW_RIGHT,
    ARROW_UP,
    ArrowTeleopConfig,
    command_for_key,
)


class ArrowTeleopCoreTests(TestCase):
    def test_arrow_keys_map_to_expected_commands(self) -> None:
        cfg = ArrowTeleopConfig(linear_speed_mps=0.05, angular_speed_radps=0.12)

        self.assertEqual(command_for_key(ARROW_UP, cfg).linear_x_mps, 0.05)
        self.assertEqual(command_for_key(ARROW_DOWN, cfg).linear_x_mps, -0.05)
        self.assertEqual(command_for_key(ARROW_LEFT, cfg).angular_z_radps, 0.12)
        self.assertEqual(command_for_key(ARROW_RIGHT, cfg).angular_z_radps, -0.12)

    def test_alternate_arrow_keys_map_to_expected_commands(self) -> None:
        cfg = ArrowTeleopConfig(linear_speed_mps=0.05, angular_speed_radps=0.12)

        self.assertEqual(command_for_key(ALT_ARROW_UP, cfg).linear_x_mps, 0.05)
        self.assertEqual(command_for_key(ALT_ARROW_DOWN, cfg).linear_x_mps, -0.05)
        self.assertEqual(command_for_key(ALT_ARROW_LEFT, cfg).angular_z_radps, 0.12)
        self.assertEqual(command_for_key(ALT_ARROW_RIGHT, cfg).angular_z_radps, -0.12)

    def test_space_stops_and_q_quits(self) -> None:
        cfg = ArrowTeleopConfig()

        stop = command_for_key(" ", cfg)
        quit_cmd = command_for_key("q", cfg)

        self.assertEqual(stop.linear_x_mps, 0.0)
        self.assertEqual(stop.angular_z_radps, 0.0)
        self.assertTrue(quit_cmd.quit)

    def test_wasd_keys_map_to_expected_commands(self) -> None:
        cfg = ArrowTeleopConfig(linear_speed_mps=0.05, angular_speed_radps=0.12)

        self.assertEqual(command_for_key("w", cfg).linear_x_mps, 0.05)
        self.assertEqual(command_for_key("s", cfg).linear_x_mps, -0.05)
        self.assertEqual(command_for_key("a", cfg).angular_z_radps, 0.12)
        self.assertEqual(command_for_key("d", cfg).angular_z_radps, -0.12)

    def test_rejects_too_fast_config(self) -> None:
        with self.assertRaises(ValueError):
            ArrowTeleopConfig(linear_speed_mps=0.5).validate()
