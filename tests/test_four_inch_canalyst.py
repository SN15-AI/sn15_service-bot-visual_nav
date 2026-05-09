from unittest import TestCase

from sn15_drive.four_inch_canalyst import (
    FakeCanFrameTransport,
    FourInchCanalystDriveBackend,
    FourInchDriveConfig,
    RpmCommand,
    encode_dual_velocity_frame,
    motor_disable_frame,
    motor_enable_sequence_frames,
    send_repeated_frame,
    twist_to_rpm,
)
from sn15_drive.interface import CommandEnvelope, DriveController
from sn15_navigation.controller import VelocityCommand


class FourInchCanalystTests(TestCase):
    def test_encodes_dual_velocity_frame(self) -> None:
        frame = encode_dual_velocity_frame(RpmCommand(left_rpm=100, right_rpm=-100))

        self.assertEqual(frame.can_id, 0x601)
        self.assertFalse(frame.extended)
        self.assertEqual(frame.data.hex(), "23ff600364009cff")

    def test_twist_to_rpm_inverts_right_motor_by_default(self) -> None:
        command = twist_to_rpm(
            VelocityCommand(linear_mps=0.319185813604723, angular_radps=0.0),
            FourInchDriveConfig(wheel_radius_m=0.0508, max_wheel_rpm=180),
        )

        self.assertEqual(command, RpmCommand(left_rpm=60, right_rpm=-60))

    def test_backend_remains_behind_drive_controller_arm_gate(self) -> None:
        transport = FakeCanFrameTransport()
        controller = DriveController(backend=FourInchCanalystDriveBackend(transport))

        rejected = controller.submit(CommandEnvelope.now(VelocityCommand(0.2, 0.0)))
        controller.arm("ARM_SN15_DRIVE")
        accepted = controller.submit(CommandEnvelope.now(VelocityCommand(0.2, 0.0)))

        self.assertFalse(rejected.accepted)
        self.assertTrue(accepted.accepted)
        self.assertEqual(len(transport.frames), 8)
        self.assertEqual(transport.frames[0].data.hex(), "23ff600300000000")
        self.assertEqual(transport.frames[-1].can_id, 0x601)

    def test_stop_sends_zero_velocity(self) -> None:
        transport = FakeCanFrameTransport()
        backend = FourInchCanalystDriveBackend(transport)

        backend.stop()

        self.assertEqual(len(transport.frames), 4)
        self.assertEqual(transport.frames[0].data.hex(), "23ff600300000000")
        self.assertEqual(transport.frames[-1].data.hex(), "23ff600300000000")

    def test_motor_enable_sequence_frames(self) -> None:
        frames = motor_enable_sequence_frames()

        self.assertEqual(len(frames), 11)
        self.assertEqual(frames[0].data.hex(), "2b0f200001000000")
        self.assertEqual(frames[1].data.hex(), "2f60600003000000")
        self.assertEqual(frames[3].data.hex(), "2b40600007000000")
        self.assertEqual(frames[-1].data.hex(), "2b05200003000000")

    def test_motor_disable_frame(self) -> None:
        self.assertEqual(motor_disable_frame().data.hex(), "2b40600006000000")

    def test_repeated_frame_helper(self) -> None:
        transport = FakeCanFrameTransport()
        frame = encode_dual_velocity_frame(RpmCommand(1, -1))

        send_repeated_frame(transport, frame, repeats=3)

        self.assertEqual(len(transport.frames), 3)
        self.assertEqual({f.data for f in transport.frames}, {frame.data})
