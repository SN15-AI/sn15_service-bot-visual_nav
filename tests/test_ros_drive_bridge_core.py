from unittest import TestCase

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.drive_bridge_core import (
    DRIVE_CONFIRM,
    ARM_TOKEN,
    CanFrame,
    CanalystTransport,
    DriveBridgeConfig,
    DriveBridgeRuntime,
    PythonCanalystTransport,
    WheelFeedback,
    WheelOdometryIntegrator,
    build_transport,
    _wheel_feedback_from_frames,
    _wheel_feedback_query_frames,
)
from sn15_bringup.run_recorder import _bgr_to_rgb, _mean_rgb_luma


class FailingVelocityTransport:
    opened = True

    def __init__(self, *_args, **_kwargs) -> None:
        self.frames: list[CanFrame] = []

    def send_frame(self, frame: CanFrame, repeats: int = 1) -> None:
        self.frames.extend([frame] * repeats)
        if frame.data.startswith(bytes((0x23, 0xFF, 0x60, 0x03))) and frame.data[4:] != bytes((0, 0, 0, 0)):
            raise RuntimeError("simulated CAN write failure")

    def close(self) -> None:
        self.opened = False


class TransientFailingTransport:
    def __init__(self, fail_first_send: bool) -> None:
        self.fail_first_send = fail_first_send
        self.opened = False
        self.frames: list[CanFrame] = []

    def open(self) -> None:
        self.opened = True

    def send_frame(self, frame: CanFrame, repeats: int = 1) -> None:
        self.frames.extend([frame] * repeats)
        if self.fail_first_send:
            self.fail_first_send = False
            raise RuntimeError("simulated transient USB timeout")

    def close(self) -> None:
        self.opened = False


class TransientTransportFactory:
    def __init__(self) -> None:
        self.transports: list[TransientFailingTransport] = []

    def __call__(self, *_args, **_kwargs) -> TransientFailingTransport:
        transport = TransientFailingTransport(fail_first_send=not self.transports)
        self.transports.append(transport)
        return transport


class RecordingTransport:
    def __init__(self, *_args, **_kwargs) -> None:
        self.opened = False
        self.frames: list[CanFrame] = []
        self.timeout_ms: int | None = None

    def open(self) -> None:
        self.opened = True

    def set_usb_timeout_ms(self, timeout_ms: int) -> None:
        self.timeout_ms = timeout_ms

    def send_frame(self, frame: CanFrame, repeats: int = 1) -> None:
        self.frames.extend([frame] * repeats)

    def receive_frames(self, limit: int = 20) -> list[CanFrame]:
        del limit
        return []

    def close(self) -> None:
        self.opened = False


class FeedbackTransport(RecordingTransport):
    def receive_frames(self, limit: int = 20) -> list[CanFrame]:
        del limit
        return [
            CanFrame(0x581, bytes((0x4B, 0x41, 0x60, 0x00, 0x37, 0x00))),
            CanFrame(0x581, bytes((0x43, 0x64, 0x60, 0x01, 0xE8, 0x03, 0x00, 0x00))),
            CanFrame(0x581, bytes((0x43, 0x64, 0x60, 0x02, 0x18, 0xFC, 0xFF, 0xFF))),
        ]


class DriveBridgeCoreTests(TestCase):
    def test_real_drive_requires_explicit_safety_tokens(self) -> None:
        with self.assertRaisesRegex(ValueError, "arm_token"):
            DriveBridgeRuntime(DriveBridgeConfig(real_drive=True, drive_confirm=DRIVE_CONFIRM))

        with self.assertRaisesRegex(ValueError, "drive_confirm"):
            DriveBridgeRuntime(DriveBridgeConfig(real_drive=True, arm_token=ARM_TOKEN))

    def test_dry_run_accepts_commands_without_arm_token(self) -> None:
        runtime = DriveBridgeRuntime(DriveBridgeConfig(real_drive=False, max_linear_mps=0.2, max_angular_radps=0.4))

        result = runtime.submit_twist(1.0, -1.0)

        self.assertTrue(result.accepted)
        self.assertEqual(result.linear_mps, 0.2)
        self.assertEqual(result.angular_radps, -0.4)
        self.assertEqual(runtime.backend_name, "null")

    def test_invalid_limits_are_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "max_linear_mps"):
            DriveBridgeRuntime(DriveBridgeConfig(max_linear_mps=0.0))

        with self.assertRaisesRegex(ValueError, "linear_deadband_mps"):
            DriveBridgeRuntime(DriveBridgeConfig(linear_deadband_mps=-0.01))

        with self.assertRaisesRegex(ValueError, "angular_deadband_radps"):
            DriveBridgeRuntime(DriveBridgeConfig(angular_deadband_radps=-0.01))

        with self.assertRaisesRegex(ValueError, "can_send_attempts"):
            DriveBridgeRuntime(DriveBridgeConfig(can_send_attempts=0))

        with self.assertRaisesRegex(ValueError, "min_nonzero_wheel_rpm"):
            DriveBridgeRuntime(DriveBridgeConfig(min_nonzero_wheel_rpm=-1))

        with self.assertRaisesRegex(ValueError, "min_nonzero_wheel_rpm"):
            DriveBridgeRuntime(DriveBridgeConfig(max_wheel_rpm=3, min_nonzero_wheel_rpm=4))

        with self.assertRaisesRegex(ValueError, "can_usb_timeout_ms"):
            DriveBridgeRuntime(DriveBridgeConfig(can_usb_timeout_ms=0))

        with self.assertRaisesRegex(ValueError, "can_batch_delay_s"):
            DriveBridgeRuntime(DriveBridgeConfig(can_batch_delay_s=-0.1))

        with self.assertRaisesRegex(ValueError, "can_open_settle_s"):
            DriveBridgeRuntime(DriveBridgeConfig(can_open_settle_s=-0.1))

        with self.assertRaisesRegex(ValueError, "can_transport_backend"):
            DriveBridgeRuntime(DriveBridgeConfig(can_transport_backend="bad"))

    def test_python_can_transport_is_default_backend(self) -> None:
        config = DriveBridgeConfig()

        self.assertIsInstance(build_transport(config), PythonCanalystTransport)
        self.assertIsInstance(build_transport(DriveBridgeConfig(can_transport_backend="canalystii")), CanalystTransport)

    def test_real_drive_send_failure_forces_zero_and_fault_latches(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                can_send_attempts=1,
            )
        )
        transport = FailingVelocityTransport()
        runtime.transport = transport
        runtime._armed = True

        result = runtime.submit_twist(0.1, 0.0)
        second = runtime.submit_twist(0.1, 0.0)

        self.assertFalse(result.accepted)
        self.assertTrue(result.faulted)
        self.assertIn("velocity send failed", result.reason)
        self.assertFalse(second.accepted)
        self.assertTrue(second.faulted)
        self.assertTrue(any(frame.data == bytes((0x23, 0xFF, 0x60, 0x03, 0, 0, 0, 0)) for frame in transport.frames))
        self.assertTrue(any(frame.data == bytes((0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00)) for frame in transport.frames))

    def test_transient_can_send_failure_retries_without_fault(self) -> None:
        factory = TransientTransportFactory()
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                can_send_attempts=2,
                can_retry_delay_s=0.0,
            ),
            transport_factory=factory,
        )
        runtime.transport = factory()
        runtime._armed = True

        result = runtime.submit_twist(0.1, 0.0)

        self.assertTrue(result.accepted)
        self.assertFalse(result.faulted)
        self.assertEqual(len(factory.transports), 1)
        self.assertEqual(len(factory.transports[0].frames), 2)

    def test_real_drive_start_sends_initial_zero_velocity(self) -> None:
        transport = RecordingTransport()
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                can_send_attempts=1,
            ),
            transport_factory=lambda _config: transport,
        )

        runtime.start()
        result = runtime.watchdog_tick()

        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "watchdog zero hold")
        self.assertTrue(runtime._zero_command_sent)
        self.assertTrue(any(frame.data == bytes((0x23, 0xFF, 0x60, 0x03, 0, 0, 0, 0)) for frame in transport.frames))

    def test_real_drive_start_fails_closed_when_required_motor_feedback_is_missing(self) -> None:
        transport = RecordingTransport()
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                can_send_attempts=1,
                require_motor_feedback_on_lock=True,
            ),
            transport_factory=lambda _config: transport,
        )

        with self.assertRaisesRegex(RuntimeError, "did not receive motor controller feedback"):
            runtime.start()

    def test_real_drive_start_accepts_required_motor_feedback_when_controller_replies(self) -> None:
        transport = FeedbackTransport()
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                can_send_attempts=1,
                require_motor_feedback_on_lock=True,
            ),
            transport_factory=lambda _config: transport,
        )

        runtime.start()

        self.assertTrue(runtime._armed)
        self.assertTrue(any(frame.data == bytes((0x40, 0x41, 0x60, 0x00, 0, 0, 0, 0)) for frame in transport.frames))

    def test_lock_wheels_faults_when_required_motor_feedback_is_missing(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                can_send_attempts=1,
                require_motor_feedback_on_lock=True,
            )
        )
        transport = RecordingTransport()
        runtime.transport = transport

        result = runtime.lock_wheels()

        self.assertFalse(result.accepted)
        self.assertTrue(result.faulted)
        self.assertIn("did not receive motor controller feedback", result.reason)

    def test_watchdog_does_not_resend_zero_after_no_command_stop(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
            )
        )
        transport = FailingVelocityTransport()
        runtime.transport = transport
        runtime._armed = True

        first = runtime.watchdog_tick()
        second = runtime.watchdog_tick()

        self.assertFalse(first.accepted)
        self.assertTrue(second.accepted)
        self.assertEqual(second.reason, "watchdog zero hold")
        self.assertEqual(
            sum(frame.data == bytes((0x23, 0xFF, 0x60, 0x03, 0, 0, 0, 0)) for frame in transport.frames),
            1,
        )

    def test_watchdog_accepts_existing_zero_hold(self) -> None:
        runtime = DriveBridgeRuntime(DriveBridgeConfig(real_drive=False))
        runtime._zero_command_sent = True
        runtime._last_command_s = None

        result = runtime.watchdog_tick()

        self.assertTrue(result.accepted)
        self.assertEqual(result.reason, "watchdog zero hold")

    def test_duplicate_zero_commands_do_not_resend_can_frames(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
            )
        )
        transport = FailingVelocityTransport()
        runtime.transport = transport
        runtime._armed = True

        first = runtime.submit_twist(0.0, 0.0)
        second = runtime.submit_twist(0.0, 0.0)

        self.assertTrue(first.accepted)
        self.assertTrue(second.accepted)
        self.assertEqual(second.reason, "accepted duplicate zero")
        self.assertEqual(
            sum(frame.data == bytes((0x23, 0xFF, 0x60, 0x03, 0, 0, 0, 0)) for frame in transport.frames),
            1,
        )

    def test_tiny_nonzero_rotation_uses_minimum_wheel_rpm(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                min_nonzero_wheel_rpm=4,
                right_motor_inverted=False,
            )
        )
        transport = RecordingTransport()
        runtime.transport = transport
        runtime._armed = True

        result = runtime.submit_twist(0.0, -0.02333333333333333)

        self.assertTrue(result.accepted)
        self.assertIn(bytes((0x23, 0xFF, 0x60, 0x03, 4, 0, 252, 255)), [frame.data for frame in transport.frames])

    def test_drive_deadband_suppresses_tiny_nonzero_rotation_before_minimum_rpm(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                min_nonzero_wheel_rpm=4,
                right_motor_inverted=False,
                angular_deadband_radps=0.06,
            )
        )
        transport = RecordingTransport()
        runtime.transport = transport
        runtime._armed = True

        result = runtime.submit_twist(0.0, -0.02333333333333333)

        self.assertTrue(result.accepted)
        self.assertEqual(result.angular_radps, 0.0)

    def test_drive_deadband_preserves_small_steering_while_translating(self) -> None:
        runtime = DriveBridgeRuntime(
            DriveBridgeConfig(
                real_drive=True,
                arm_token=ARM_TOKEN,
                drive_confirm=DRIVE_CONFIRM,
                can_frame_repeats=1,
                min_nonzero_wheel_rpm=4,
                right_motor_inverted=False,
                linear_deadband_mps=0.015,
                angular_deadband_radps=0.06,
            )
        )
        transport = RecordingTransport()
        runtime.transport = transport
        runtime._armed = True

        result = runtime.submit_twist(0.12, -0.04)

        self.assertTrue(result.accepted)
        self.assertEqual(result.linear_mps, 0.12)
        self.assertEqual(result.angular_radps, -0.04)
        self.assertEqual([frame.data for frame in transport.frames], [bytes((0x23, 0xFF, 0x60, 0x03, 0x18, 0x00, 0x15, 0x00))])

    def test_wheel_feedback_query_frames_match_controller_registers(self) -> None:
        frames = _wheel_feedback_query_frames(0x601)

        self.assertEqual([frame.can_id for frame in frames], [0x601, 0x601, 0x601])
        self.assertEqual(frames[0].data, bytes((0x40, 0x41, 0x60, 0x00, 0, 0, 0, 0)))
        self.assertEqual(frames[1].data, bytes((0x43, 0x64, 0x60, 0x01, 0, 0, 0, 0)))
        self.assertEqual(frames[2].data, bytes((0x43, 0x64, 0x60, 0x02, 0, 0, 0, 0)))

    def test_wheel_feedback_parses_sdo_position_responses(self) -> None:
        frames = [
            CanFrame(0x581, bytes((0x4B, 0x41, 0x60, 0x00, 0x37, 0x00))),
            CanFrame(0x581, bytes((0x43, 0x64, 0x60, 0x01, 0xE8, 0x03, 0x00, 0x00))),
            CanFrame(0x581, bytes((0x43, 0x64, 0x60, 0x02, 0x18, 0xFC, 0xFF, 0xFF))),
        ]

        feedback = _wheel_feedback_from_frames(frames, motor_can_id=0x601)

        self.assertEqual(feedback, WheelFeedback(left_position_counts=1000, right_position_counts=-1000, statusword=0x37))

    def test_wheel_odometry_integrates_forward_motion(self) -> None:
        integrator = WheelOdometryIntegrator(
            counts_per_revolution=1000,
            wheel_radius_m=1.0 / (2.0 * 3.141592653589793),
            wheel_base_m=0.5,
            right_position_inverted=True,
        )

        first = integrator.update(WheelFeedback(0, 0), 10.0)
        second = integrator.update(WheelFeedback(1000, -1000), 11.0)

        self.assertIsNone(first)
        self.assertIsNotNone(second)
        assert second is not None
        self.assertAlmostEqual(second.x_m, 1.0, places=6)
        self.assertAlmostEqual(second.y_m, 0.0, places=6)
        self.assertAlmostEqual(second.yaw_rad, 0.0, places=6)
        self.assertAlmostEqual(second.linear_mps, 1.0, places=6)
        self.assertAlmostEqual(second.angular_radps, 0.0, places=6)

    def test_wheel_odometry_reset_starts_new_origin(self) -> None:
        integrator = WheelOdometryIntegrator(
            counts_per_revolution=1000,
            wheel_radius_m=1.0 / (2.0 * 3.141592653589793),
            wheel_base_m=0.5,
            right_position_inverted=True,
        )

        integrator.update(WheelFeedback(0, 0), 10.0)
        before_reset = integrator.update(WheelFeedback(1000, -1000), 11.0)
        integrator.reset()
        reset_origin = integrator.update(WheelFeedback(1000, -1000), 12.0)
        after_reset = integrator.update(WheelFeedback(1500, -1500), 13.0)

        self.assertIsNotNone(before_reset)
        self.assertIsNone(reset_origin)
        self.assertIsNotNone(after_reset)
        assert after_reset is not None
        self.assertAlmostEqual(after_reset.x_m, 0.5, places=6)
        self.assertAlmostEqual(after_reset.y_m, 0.0, places=6)
        self.assertAlmostEqual(after_reset.yaw_rad, 0.0, places=6)

    def test_run_recorder_image_helpers_are_deterministic(self) -> None:
        self.assertEqual(_bgr_to_rgb(bytes((1, 2, 3, 4, 5, 6))), bytes((3, 2, 1, 6, 5, 4)))
        self.assertAlmostEqual(_mean_rgb_luma(bytes((255, 255, 255, 0, 0, 0))), 127.5)
