from __future__ import annotations

from dataclasses import dataclass
from math import pi
from time import monotonic, sleep
from typing import Any


ARM_TOKEN = "ARM_SN15_DRIVE"
DRIVE_CONFIRM = "ROAST_COMPATIBLE_MOTION"


@dataclass(frozen=True)
class DriveBridgeConfig:
    real_drive: bool = False
    arm_token: str = ""
    drive_confirm: str = ""
    max_linear_mps: float = 0.30
    max_angular_radps: float = 0.65
    linear_deadband_mps: float = 0.0
    angular_deadband_radps: float = 0.0
    command_timeout_s: float = 0.20
    watchdog_timeout_s: float = 0.35
    wheel_base_m: float = 0.46
    wheel_radius_m: float = 0.0508
    max_wheel_rpm: int = 120
    min_nonzero_wheel_rpm: int = 4
    motor_can_id: int = 0x601
    right_motor_inverted: bool = True
    can_transport_backend: str = "python_can"
    can_frame_repeats: int = 4
    can_device_index: int = 0
    can_channel: int = 0
    can_bitrate: int = 500_000
    can_send_attempts: int = 3
    can_retry_delay_s: float = 0.005
    can_usb_timeout_ms: int = 1000
    can_startup_usb_timeout_ms: int = 1000
    can_batch_delay_s: float = 0.001
    can_open_settle_s: float = 0.05
    can_stop_channel_on_close: bool = False

    def validate(self) -> None:
        if self.real_drive and self.arm_token != ARM_TOKEN:
            raise ValueError("real drive requires arm_token=ARM_SN15_DRIVE")
        if self.real_drive and self.drive_confirm != DRIVE_CONFIRM:
            raise ValueError("real drive requires drive_confirm=ROAST_COMPATIBLE_MOTION")
        if self.max_linear_mps <= 0:
            raise ValueError("max_linear_mps must be positive")
        if self.max_angular_radps <= 0:
            raise ValueError("max_angular_radps must be positive")
        if self.linear_deadband_mps < 0:
            raise ValueError("linear_deadband_mps must be non-negative")
        if self.angular_deadband_radps < 0:
            raise ValueError("angular_deadband_radps must be non-negative")
        if self.min_nonzero_wheel_rpm < 0:
            raise ValueError("min_nonzero_wheel_rpm must be non-negative")
        if self.min_nonzero_wheel_rpm > self.max_wheel_rpm:
            raise ValueError("min_nonzero_wheel_rpm must be less than or equal to max_wheel_rpm")
        if self.command_timeout_s <= 0:
            raise ValueError("command_timeout_s must be positive")
        if self.watchdog_timeout_s <= 0:
            raise ValueError("watchdog_timeout_s must be positive")
        if self.can_frame_repeats <= 0:
            raise ValueError("can_frame_repeats must be positive")
        if self.can_transport_backend not in {"python_can", "canalystii"}:
            raise ValueError("can_transport_backend must be 'python_can' or 'canalystii'")
        if self.can_send_attempts <= 0:
            raise ValueError("can_send_attempts must be positive")
        if self.can_retry_delay_s < 0:
            raise ValueError("can_retry_delay_s must be non-negative")
        if self.can_usb_timeout_ms <= 0:
            raise ValueError("can_usb_timeout_ms must be positive")
        if self.can_startup_usb_timeout_ms <= 0:
            raise ValueError("can_startup_usb_timeout_ms must be positive")
        if self.can_batch_delay_s < 0:
            raise ValueError("can_batch_delay_s must be non-negative")
        if self.can_open_settle_s < 0:
            raise ValueError("can_open_settle_s must be non-negative")


@dataclass(frozen=True)
class CommandResult:
    accepted: bool
    reason: str
    linear_mps: float
    angular_radps: float
    backend: str
    armed: bool
    estopped: bool
    wheels_unlocked: bool = False
    faulted: bool = False


@dataclass(frozen=True)
class CanFrame:
    can_id: int
    data: bytes


class CanalystTransport:
    def __init__(self, config: DriveBridgeConfig) -> None:
        self.config = config
        self._device: Any | None = None
        self._message_factory: Any | None = None
        self.opened = False

    def open(self) -> None:
        import canalystii

        self._message_factory = canalystii.Message
        self._device = canalystii.CanalystDevice(
            device_index=self.config.can_device_index,
            bitrate=self.config.can_bitrate,
            timing0=None,
            timing1=None,
        )
        self._device._dev.default_timeout = self.config.can_usb_timeout_ms
        self.opened = True
        if self.config.can_open_settle_s > 0:
            sleep(self.config.can_open_settle_s)

    def set_usb_timeout_ms(self, timeout_ms: int) -> None:
        if self._device is not None:
            self._device._dev.default_timeout = timeout_ms

    def send_frame(self, frame: CanFrame, repeats: int = 1) -> None:
        if not self.opened or self._device is None or self._message_factory is None:
            raise RuntimeError("CANalyst transport is not open")
        data = tuple(frame.data) + (0,) * (8 - len(frame.data))
        msg = self._message_factory(can_id=frame.can_id, remote=False, extended=False, data_len=len(frame.data), data=data)
        self._device.send(self.config.can_channel, [msg] * repeats)

    def close(self) -> None:
        if self.opened and self._device is not None and self.config.can_stop_channel_on_close:
            self._device.stop(self.config.can_channel)
        self.opened = False
        self._device = None


class PythonCanalystTransport:
    def __init__(self, config: DriveBridgeConfig) -> None:
        self.config = config
        self._bus: Any | None = None
        self._message_factory: Any | None = None
        self.opened = False

    def open(self) -> None:
        import can

        self._message_factory = can.Message
        self._bus = can.interface.Bus(
            interface="canalystii",
            channel=self.config.can_channel,
            device=self.config.can_device_index,
            bitrate=self.config.can_bitrate,
        )
        self.opened = True
        if self.config.can_open_settle_s > 0:
            sleep(self.config.can_open_settle_s)

    def set_usb_timeout_ms(self, timeout_ms: int) -> None:
        del timeout_ms

    def send_frame(self, frame: CanFrame, repeats: int = 1) -> None:
        if not self.opened or self._bus is None or self._message_factory is None:
            raise RuntimeError("python-can CANalyst transport is not open")
        msg = self._message_factory(
            arbitration_id=frame.can_id,
            data=list(frame.data),
            is_extended_id=False,
            is_remote_frame=False,
            channel=self.config.can_channel,
        )
        timeout_s = self.config.can_usb_timeout_ms / 1000.0
        for _ in range(repeats):
            self._bus.send(msg, timeout=timeout_s)
            if self.config.can_batch_delay_s > 0:
                sleep(self.config.can_batch_delay_s)

    def close(self) -> None:
        if self._bus is not None:
            try:
                self._bus.flush_tx_buffer(self.config.can_channel)
            except Exception:
                pass
            try:
                self._bus.shutdown()
            except Exception:
                pass
        self.opened = False
        self._bus = None


def build_transport(config: DriveBridgeConfig):
    if config.can_transport_backend == "python_can":
        return PythonCanalystTransport(config)
    return CanalystTransport(config)


class DriveBridgeRuntime:
    def __init__(self, config: DriveBridgeConfig, transport_factory: Any | None = None) -> None:
        config.validate()
        self.config = config
        self.transport: CanalystTransport | None = None
        self._transport_factory = transport_factory or build_transport
        self._armed = False
        self._estopped = False
        self._estop_reason = ""
        self._faulted = False
        self._fault_reason = ""
        self._wheels_unlocked = False
        self._last_command_s: float | None = None
        self._zero_command_sent = False

    @property
    def backend_name(self) -> str:
        return "four_inch_canalyst" if self.config.real_drive else "null"

    @property
    def wheels_unlocked(self) -> bool:
        return self._wheels_unlocked

    def start(self) -> None:
        if not self.config.real_drive:
            return
        self.transport = self._transport_factory(self.config)
        try:
            self.transport.open()
            self.transport.set_usb_timeout_ms(self.config.can_startup_usb_timeout_ms)
            self._send_enable_sequence()
            self._send_velocity(0.0, 0.0)
            self._last_command_s = monotonic()
            self._zero_command_sent = True
        finally:
            if self.transport is not None:
                self.transport.set_usb_timeout_ms(self.config.can_usb_timeout_ms)
        self._armed = True
        self._wheels_unlocked = False

    def submit_twist(self, linear_mps: float, angular_radps: float, source: str = "ros_cmd_vel") -> CommandResult:
        del source
        if self._faulted:
            return self._result(False, f"drive bridge faulted: {self._fault_reason}", 0.0, 0.0)
        if self._wheels_unlocked:
            return self._result(False, "wheels are unlocked for manual movement", 0.0, 0.0)
        if self._estopped:
            self.stop()
            return self._result(False, f"drive is estopped: {self._estop_reason}", 0.0, 0.0)
        if self.config.real_drive and not self._armed:
            self.stop()
            return self._result(False, "drive is not armed", 0.0, 0.0)
        limited_linear = _clamp(linear_mps, -self.config.max_linear_mps, self.config.max_linear_mps)
        limited_angular = _clamp(angular_radps, -self.config.max_angular_radps, self.config.max_angular_radps)
        limited_linear, limited_angular = _apply_twist_deadband(
            limited_linear,
            limited_angular,
            self.config.linear_deadband_mps,
            self.config.angular_deadband_radps,
        )
        if self.config.real_drive and limited_linear == 0.0 and limited_angular == 0.0 and self._zero_command_sent:
            self._last_command_s = monotonic()
            return self._result(True, "accepted duplicate zero", 0.0, 0.0)
        try:
            self._send_velocity(limited_linear, limited_angular)
        except Exception as exc:
            return self._fault(f"velocity send failed: {exc}")
        self._last_command_s = monotonic()
        self._zero_command_sent = limited_linear == 0.0 and limited_angular == 0.0
        return self._result(True, "accepted", limited_linear, limited_angular)

    def watchdog_tick(self) -> CommandResult:
        if self._faulted:
            return self._result(False, f"drive bridge faulted: {self._fault_reason}", 0.0, 0.0)
        if self._wheels_unlocked:
            return self._result(True, "wheels unlocked", 0.0, 0.0)
        if self._last_command_s is None:
            if self._zero_command_sent:
                return self._result(True, "watchdog zero hold", 0.0, 0.0)
            return self._stop_or_fault("no command received")
        elapsed_s = monotonic() - self._last_command_s
        if elapsed_s > self.config.watchdog_timeout_s:
            return self._stop_or_fault(f"watchdog timeout: {elapsed_s:.3f}s")
        return self._result(True, "watchdog ok", 0.0, 0.0)

    def estop(self, reason: str) -> CommandResult:
        self._estopped = True
        self._estop_reason = reason
        self._armed = False
        self.stop()
        return self._result(False, f"estop triggered: {reason}", 0.0, 0.0)

    def unlock_wheels(self) -> CommandResult:
        if self._faulted:
            return self._result(False, f"drive bridge faulted: {self._fault_reason}", 0.0, 0.0)
        try:
            self.force_zero_and_disable()
        except Exception as exc:
            return self._fault(f"unlock wheels failed: {exc}")
        self._armed = False
        self._wheels_unlocked = True
        return self._result(True, "wheels unlocked for manual movement", 0.0, 0.0)

    def lock_wheels(self) -> CommandResult:
        if self._faulted:
            return self._result(False, f"drive bridge faulted: {self._fault_reason}", 0.0, 0.0)
        if self._estopped:
            return self._result(False, f"drive is estopped: {self._estop_reason}", 0.0, 0.0)
        try:
            if self.config.real_drive:
                self._ensure_transport_open()
                self._send_enable_sequence()
                self._send_velocity(0.0, 0.0)
            self._armed = True
            self._wheels_unlocked = False
            self._last_command_s = monotonic()
            self._zero_command_sent = True
        except Exception as exc:
            return self._fault(f"lock wheels failed: {exc}")
        return self._result(True, "wheels locked and drive bridge re-armed", 0.0, 0.0)

    def stop(self) -> None:
        if self.config.real_drive and self._zero_command_sent and self._last_command_s is None:
            return
        self._send_velocity(0.0, 0.0)
        self._last_command_s = None
        self._zero_command_sent = True

    def close(self) -> None:
        try:
            self.force_zero_and_disable()
        finally:
            if self.transport is not None:
                self.transport.close()
                self.transport = None

    def force_zero_and_disable(self) -> None:
        if not self.config.real_drive:
            self._last_command_s = None
            return
        last_error: Exception | None = None
        for _ in range(2):
            try:
                self._ensure_transport_open()
                self._send_repeated(_velocity_frame(self.config.motor_can_id, 0, 0), repeats=max(self.config.can_frame_repeats, 20))
                self._send_repeated(_disable_frame(self.config.motor_can_id), repeats=max(self.config.can_frame_repeats, 20))
                self._last_command_s = None
                self._zero_command_sent = True
                return
            except Exception as exc:
                last_error = exc
                self._reopen_transport()
        if last_error is not None:
            raise RuntimeError(f"failed to force zero and disable motor controller: {last_error}") from last_error

    def _send_velocity(self, linear_mps: float, angular_radps: float) -> None:
        if not self.config.real_drive:
            return
        left_mps = linear_mps - angular_radps * self.config.wheel_base_m / 2.0
        right_mps = linear_mps + angular_radps * self.config.wheel_base_m / 2.0
        left_rpm = _clamp_int(_mps_to_rpm(left_mps, self.config.wheel_radius_m), -self.config.max_wheel_rpm, self.config.max_wheel_rpm)
        right_rpm = _clamp_int(_mps_to_rpm(right_mps, self.config.wheel_radius_m), -self.config.max_wheel_rpm, self.config.max_wheel_rpm)
        left_rpm = _apply_min_nonzero_rpm(left_mps, left_rpm, self.config.min_nonzero_wheel_rpm)
        right_rpm = _apply_min_nonzero_rpm(right_mps, right_rpm, self.config.min_nonzero_wheel_rpm)
        if self.config.right_motor_inverted:
            right_rpm = -right_rpm
        self._send_repeated(_velocity_frame(self.config.motor_can_id, left_rpm, right_rpm))

    def _send_enable_sequence(self) -> None:
        for payload in (
            bytes((0x2B, 0x0F, 0x20, 0x00, 0x01, 0x00, 0x00, 0x00)),
            bytes((0x2F, 0x60, 0x60, 0x00, 0x03, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x40, 0x60, 0x00, 0x07, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x83, 0x60, 0x01, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x83, 0x60, 0x02, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x84, 0x60, 0x01, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x23, 0x84, 0x60, 0x02, 0x64, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x40, 0x60, 0x00, 0x0F, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x05, 0x20, 0x00, 0x03, 0x00, 0x00, 0x00)),
            bytes((0x2B, 0x05, 0x20, 0x00, 0x03, 0x00, 0x00, 0x00)),
        ):
            self._send_repeated(CanFrame(self.config.motor_can_id, payload))

    def _send_disable(self) -> None:
        self._send_repeated(_disable_frame(self.config.motor_can_id))

    def _send_repeated(self, frame: CanFrame, repeats: int | None = None) -> None:
        if not self.config.real_drive:
            return
        remaining = repeats or self.config.can_frame_repeats
        while remaining > 0:
            batch_size = min(remaining, self.config.can_frame_repeats)
            self._send_frame_with_retries(frame, repeats=batch_size)
            remaining -= batch_size
            if self.config.can_batch_delay_s > 0:
                sleep(self.config.can_batch_delay_s)

    def _send_frame_with_retries(self, frame: CanFrame, repeats: int) -> None:
        last_error: Exception | None = None
        for attempt in range(self.config.can_send_attempts):
            try:
                self._ensure_transport_open()
                if self.transport is None:
                    raise RuntimeError("CANalyst transport is not available")
                self.transport.send_frame(frame, repeats=repeats)
                return
            except Exception as exc:
                last_error = exc
                if attempt + 1 >= self.config.can_send_attempts:
                    break
                if self.config.can_retry_delay_s > 0:
                    sleep(self.config.can_retry_delay_s)
        raise RuntimeError(f"CAN send failed after {self.config.can_send_attempts} attempts: {last_error}") from last_error

    def _stop_or_fault(self, reason: str) -> CommandResult:
        try:
            self.stop()
            return self._result(False, reason, 0.0, 0.0)
        except Exception as exc:
            return self._fault(f"{reason}; stop failed: {exc}")

    def _fault(self, reason: str) -> CommandResult:
        self._faulted = True
        self._fault_reason = reason
        self._armed = False
        try:
            self.force_zero_and_disable()
        except Exception as exc:
            self._fault_reason = f"{reason}; emergency stop failed: {exc}"
        return self._result(False, self._fault_reason, 0.0, 0.0)

    def _ensure_transport_open(self) -> None:
        if not self.config.real_drive:
            return
        if self.transport is None:
            self.transport = self._transport_factory(self.config)
        if not self.transport.opened:
            self.transport.open()

    def _reopen_transport(self) -> None:
        if self.transport is not None:
            try:
                self.transport.close()
            except Exception:
                pass
        self.transport = None

    def _result(self, accepted: bool, reason: str, linear_mps: float, angular_radps: float) -> CommandResult:
        return CommandResult(
            accepted=accepted,
            reason=reason,
            linear_mps=linear_mps,
            angular_radps=angular_radps,
            backend=self.backend_name,
            armed=self._armed,
            estopped=self._estopped,
            wheels_unlocked=self._wheels_unlocked,
            faulted=self._faulted,
        )


def _velocity_frame(can_id: int, left_rpm: int, right_rpm: int) -> CanFrame:
    payload = bytes((0x23, 0xFF, 0x60, 0x03)) + _int16_le(left_rpm) + _int16_le(right_rpm)
    return CanFrame(can_id, payload)


def _disable_frame(can_id: int) -> CanFrame:
    return CanFrame(can_id, bytes((0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00)))


def _mps_to_rpm(linear_mps: float, wheel_radius_m: float) -> int:
    return int(round((linear_mps / wheel_radius_m) * 60.0 / (2.0 * pi)))


def _apply_min_nonzero_rpm(linear_mps: float, rpm: int, min_nonzero_rpm: int) -> int:
    if min_nonzero_rpm <= 0 or linear_mps == 0.0 or abs(rpm) >= min_nonzero_rpm:
        return rpm
    return min_nonzero_rpm if linear_mps > 0.0 else -min_nonzero_rpm


def _apply_twist_deadband(
    linear_mps: float,
    angular_radps: float,
    linear_deadband_mps: float,
    angular_deadband_radps: float,
) -> tuple[float, float]:
    if abs(linear_mps) < linear_deadband_mps:
        linear_mps = 0.0
    if linear_mps == 0.0 and abs(angular_radps) < angular_deadband_radps:
        angular_radps = 0.0
    return linear_mps, angular_radps


def _int16_le(value: int) -> bytes:
    return int(value).to_bytes(2, byteorder="little", signed=True)


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def _clamp_int(value: int, lower: int, upper: int) -> int:
    return max(lower, min(upper, value))
