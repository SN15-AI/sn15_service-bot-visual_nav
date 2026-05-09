from unittest import TestCase

from sn15_drive.differential import (
    DifferentialDriveBackend,
    DifferentialDriveConfig,
    FakeTransport,
    WheelCommand,
    parse_wheel_command,
    serialize_wheel_command,
    twist_to_wheels,
)
from sn15_drive.interface import CommandEnvelope, DriveController
from sn15_navigation.controller import VelocityCommand


class DifferentialDriveTests(TestCase):
    def test_twist_to_wheels_for_forward_motion(self) -> None:
        wheels = twist_to_wheels(
            VelocityCommand(0.3, 0.0),
            DifferentialDriveConfig(wheel_radius_m=0.1),
        )

        self.assertAlmostEqual(wheels.left_radps, 3.0)
        self.assertAlmostEqual(wheels.right_radps, 3.0)

    def test_serialization_round_trip(self) -> None:
        config = DifferentialDriveConfig(protocol_version=1)
        line = serialize_wheel_command(WheelCommand(1.25, -2.5), config)

        parsed = parse_wheel_command(line)

        self.assertEqual(parsed, WheelCommand(1.25, -2.5))

    def test_backend_writes_only_when_controller_is_armed(self) -> None:
        transport = FakeTransport()
        controller = DriveController(backend=DifferentialDriveBackend(transport))

        rejected = controller.submit(CommandEnvelope.now(VelocityCommand(0.2, 0.0)))
        controller.arm("ARM_SN15_DRIVE")
        accepted = controller.submit(CommandEnvelope.now(VelocityCommand(0.2, 0.0)))

        self.assertFalse(rejected.accepted)
        self.assertTrue(accepted.accepted)
        self.assertEqual(len(transport.lines), 2)
        self.assertIn("left=0.0000 right=0.0000", transport.lines[0])
        self.assertIn("SN15D", transport.lines[1])

    def test_backend_rejects_bad_ack(self) -> None:
        backend = DifferentialDriveBackend(FakeTransport(response="ERR"))

        with self.assertRaises(RuntimeError):
            backend.send(VelocityCommand(0.1, 0.0))
