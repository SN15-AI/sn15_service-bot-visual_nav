from time import monotonic, sleep
from unittest import TestCase

from sn15_drive.interface import CommandEnvelope, DriveController, DriveSafetyConfig, NullDrive
from sn15_navigation.controller import VelocityCommand


class DriveInterfaceTests(TestCase):
    def test_unarmed_controller_rejects_command_and_stops(self) -> None:
        backend = NullDrive()
        controller = DriveController(backend=backend)

        result = controller.submit(CommandEnvelope.now(VelocityCommand(0.2, 0.0)))

        self.assertFalse(result.accepted)
        self.assertEqual(result.command_sent, VelocityCommand(0.0, 0.0))
        self.assertEqual(backend.stop_count, 1)

    def test_arm_token_required(self) -> None:
        controller = DriveController()

        self.assertFalse(controller.arm("wrong"))
        self.assertTrue(controller.arm("ARM_SN15_DRIVE"))

    def test_armed_controller_clamps_command(self) -> None:
        backend = NullDrive()
        controller = DriveController(
            backend=backend,
            config=DriveSafetyConfig(max_linear_mps=0.4, max_angular_radps=0.8),
        )
        controller.arm("ARM_SN15_DRIVE")

        result = controller.submit(CommandEnvelope.now(VelocityCommand(2.0, -2.0)))

        self.assertTrue(result.accepted)
        self.assertEqual(result.command_sent, VelocityCommand(0.4, -0.8))
        self.assertEqual(backend.commands[-1], VelocityCommand(0.4, -0.8))

    def test_stale_command_is_rejected(self) -> None:
        controller = DriveController(config=DriveSafetyConfig(command_timeout_s=0.01))
        controller.arm("ARM_SN15_DRIVE")
        envelope = CommandEnvelope(VelocityCommand(0.2, 0.0), created_monotonic_s=monotonic() - 1.0)

        result = controller.submit(envelope)

        self.assertFalse(result.accepted)
        self.assertIn("stale command", result.reason)

    def test_watchdog_stops_after_timeout(self) -> None:
        backend = NullDrive()
        controller = DriveController(backend=backend, config=DriveSafetyConfig(watchdog_timeout_s=0.01))
        controller.arm("ARM_SN15_DRIVE")
        controller.submit(CommandEnvelope.now(VelocityCommand(0.1, 0.0)))
        sleep(0.02)

        result = controller.watchdog_tick()

        self.assertFalse(result.accepted)
        self.assertIn("watchdog timeout", result.reason)
        self.assertEqual(backend.commands[-1], VelocityCommand(0.0, 0.0))

    def test_estop_latches_until_reset(self) -> None:
        controller = DriveController()
        controller.arm("ARM_SN15_DRIVE")

        estop = controller.trigger_estop("test")
        rejected = controller.submit(CommandEnvelope.now(VelocityCommand(0.1, 0.0)))

        self.assertFalse(estop.accepted)
        self.assertFalse(controller.arm("ARM_SN15_DRIVE"))
        self.assertFalse(rejected.accepted)
        self.assertIn("estopped", rejected.reason)
        self.assertFalse(controller.reset_estop("bad"))
        self.assertTrue(controller.reset_estop("RESET_SN15_ESTOP"))
        self.assertTrue(controller.arm("ARM_SN15_DRIVE"))
