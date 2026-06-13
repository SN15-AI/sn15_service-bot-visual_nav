from unittest import TestCase

from sn15_bringup.manual_teleop_relay_core import ManualTeleopConfig, ManualTeleopState


class ManualTeleopRelayCoreTests(TestCase):
    def test_direction_commands_use_configured_speeds(self) -> None:
        state = ManualTeleopState(ManualTeleopConfig(linear_speed_mps=0.05, angular_speed_radps=0.1))

        forward = state.command("forward", now_s=1.0)
        left = state.command("left", now_s=1.1)
        right = state.command("right", now_s=1.2)
        back = state.command("back", now_s=1.3)

        self.assertEqual(forward.linear_x_mps, 0.05)
        self.assertEqual(left.angular_z_radps, 0.1)
        self.assertEqual(right.angular_z_radps, -0.1)
        self.assertEqual(back.linear_x_mps, -0.05)

    def test_watchdog_expires_motion_without_refresh(self) -> None:
        state = ManualTeleopState(ManualTeleopConfig(command_timeout_s=0.35))

        active = state.command("forward", now_s=10.0)
        expired = state.current(now_s=10.5)

        self.assertTrue(active.active)
        self.assertFalse(expired.active)
        self.assertEqual(expired.linear_x_mps, 0.0)
        self.assertEqual(expired.angular_z_radps, 0.0)

    def test_latched_motion_continues_until_stop(self) -> None:
        state = ManualTeleopState(ManualTeleopConfig(command_timeout_s=0.35, latch_commands=True))

        active = state.command("forward", now_s=10.0)
        still_active = state.current(now_s=20.0)
        stopped = state.command("stop", now_s=20.1)

        self.assertTrue(active.active)
        self.assertTrue(still_active.active)
        self.assertEqual(still_active.linear_x_mps, active.linear_x_mps)
        self.assertFalse(stopped.active)

    def test_stop_command_immediately_zeroes_motion(self) -> None:
        state = ManualTeleopState(ManualTeleopConfig())

        state.command("forward", now_s=2.0)
        stopped = state.command("stop", now_s=2.1)

        self.assertFalse(stopped.active)
        self.assertEqual(stopped.linear_x_mps, 0.0)
        self.assertEqual(stopped.angular_z_radps, 0.0)
