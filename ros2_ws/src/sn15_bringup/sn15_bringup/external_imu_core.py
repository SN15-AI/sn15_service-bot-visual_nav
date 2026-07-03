from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, sin


GRAVITY_MPS2 = 9.80665
DEG_TO_RAD = pi / 180.0


@dataclass(frozen=True)
class ExternalImuSample:
    linear_acceleration_mps2: tuple[float, float, float]
    angular_velocity_radps: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float] | None = None
    temperature_c: float | None = None


@dataclass(frozen=True)
class WitParserStats:
    packets: int = 0
    bad_checksums: int = 0
    samples: int = 0
    buffered_bytes: int = 0


class WitImuParser:
    """Parser for common WIT/JY901 0x55 binary IMU packets."""

    PACKET_SIZE = 11

    def __init__(self) -> None:
        self._buffer = bytearray()
        self._accel_mps2: tuple[float, float, float] | None = None
        self._gyro_radps: tuple[float, float, float] | None = None
        self._orientation_xyzw: tuple[float, float, float, float] | None = None
        self._temperature_c: float | None = None
        self._packets = 0
        self._bad_checksums = 0
        self._samples = 0

    @property
    def stats(self) -> WitParserStats:
        return WitParserStats(
            packets=self._packets,
            bad_checksums=self._bad_checksums,
            samples=self._samples,
            buffered_bytes=len(self._buffer),
        )

    def feed(self, data: bytes) -> list[ExternalImuSample]:
        if data:
            self._buffer.extend(data)
        samples: list[ExternalImuSample] = []
        while len(self._buffer) >= self.PACKET_SIZE:
            if self._buffer[0] != 0x55:
                del self._buffer[0]
                continue
            packet = bytes(self._buffer[: self.PACKET_SIZE])
            if (sum(packet[:10]) & 0xFF) != packet[10]:
                self._bad_checksums += 1
                del self._buffer[0]
                continue
            del self._buffer[: self.PACKET_SIZE]
            self._packets += 1
            packet_type = packet[1]
            values = tuple(_int16_le(packet[offset : offset + 2]) for offset in (2, 4, 6, 8))
            if packet_type == 0x51:
                scale = 16.0 * GRAVITY_MPS2 / 32768.0
                self._accel_mps2 = (values[0] * scale, values[1] * scale, values[2] * scale)
                self._temperature_c = values[3] / 100.0
            elif packet_type == 0x52:
                scale = 2000.0 * DEG_TO_RAD / 32768.0
                self._gyro_radps = (values[0] * scale, values[1] * scale, values[2] * scale)
                self._temperature_c = values[3] / 100.0
                sample = self._make_sample()
                if sample is not None:
                    samples.append(sample)
            elif packet_type == 0x53:
                angle_scale = 180.0 * DEG_TO_RAD / 32768.0
                roll = values[0] * angle_scale
                pitch = values[1] * angle_scale
                yaw = values[2] * angle_scale
                self._orientation_xyzw = _quaternion_from_rpy(roll, pitch, yaw)
                self._temperature_c = values[3] / 100.0
                sample = self._make_sample()
                if sample is not None:
                    samples.append(sample)
        self._samples += len(samples)
        return samples

    def _make_sample(self) -> ExternalImuSample | None:
        if self._accel_mps2 is None or self._gyro_radps is None:
            return None
        return ExternalImuSample(
            linear_acceleration_mps2=self._accel_mps2,
            angular_velocity_radps=self._gyro_radps,
            orientation_xyzw=self._orientation_xyzw,
            temperature_c=self._temperature_c,
        )


def _int16_le(data: bytes) -> int:
    return int.from_bytes(data, byteorder="little", signed=True)


def _quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr = cos(roll * 0.5)
    sr = sin(roll * 0.5)
    cp = cos(pitch * 0.5)
    sp = sin(pitch * 0.5)
    cy = cos(yaw * 0.5)
    sy = sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )
