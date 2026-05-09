from __future__ import annotations

from dataclasses import dataclass
from random import Random
from time import monotonic, sleep, time
from typing import Iterator, Protocol


@dataclass(frozen=True)
class CameraFrame:
    stream: str
    timestamp_ns: int
    width: int
    height: int
    encoding: str
    payload: bytes
    depth_valid_ratio: float | None = None
    sequence: int = 0


@dataclass(frozen=True)
class ImuSample:
    timestamp_ns: int
    accel_mps2: tuple[float, float, float]
    gyro_radps: tuple[float, float, float]
    sequence: int = 0


@dataclass(frozen=True)
class FeatureTrackSample:
    stream: str
    timestamp_ns: int
    features: tuple[dict[str, object], ...]
    sequence: int = 0


class CameraSource(Protocol):
    def required_streams(self) -> tuple[str, ...]:
        ...

    def capabilities(self) -> dict[str, object]:
        ...

    def calibration_json(self) -> str | None:
        ...

    def frames(self, duration_s: float | None = None) -> Iterator[CameraFrame | ImuSample | FeatureTrackSample]:
        ...


class SyntheticCameraSource:
    """Deterministic source used for CI and recorder validation."""

    def __init__(self, fps: float = 10.0, seed: int = 15) -> None:
        if fps <= 0.0:
            raise ValueError("fps must be positive")
        self.fps = fps
        self._random = Random(seed)

    def required_streams(self) -> tuple[str, ...]:
        return ("rgb", "left", "right", "depth", "imu")

    def capabilities(self) -> dict[str, object]:
        return {
            "synthetic": True,
            "sockets": ["CAM_A", "CAM_B", "CAM_C"],
            "has_imu": True,
            "has_stereo": True,
            "booted_usb_speed": "synthetic",
            "mxid": "synthetic",
        }

    def calibration_json(self) -> str | None:
        return None

    def frames(self, duration_s: float | None = None) -> Iterator[CameraFrame | ImuSample | FeatureTrackSample]:
        start = monotonic()
        sequence = 0
        period_s = 1.0 / self.fps
        while duration_s is None or monotonic() - start < duration_s:
            timestamp_ns = time_ns()
            yield self._frame("rgb", timestamp_ns, 640, 400, "rgb8", sequence)
            yield self._frame("left", timestamp_ns, 640, 400, "mono8", sequence)
            yield self._frame("right", timestamp_ns, 640, 400, "mono8", sequence)
            yield self._frame("depth", timestamp_ns, 640, 400, "depth_u16_le", sequence, 0.72)
            yield ImuSample(
                timestamp_ns=timestamp_ns,
                accel_mps2=(0.0, 0.0, 9.81),
                gyro_radps=(0.0, 0.0, 0.0),
                sequence=sequence,
            )
            sequence += 1
            elapsed = monotonic() - start
            expected_next = sequence * period_s
            sleep(max(0.0, expected_next - elapsed))

    def _frame(
        self,
        stream: str,
        timestamp_ns: int,
        width: int,
        height: int,
        encoding: str,
        sequence: int,
        depth_valid_ratio: float | None = None,
    ) -> CameraFrame:
        channels = 3 if encoding == "rgb8" else 1
        bytes_per_channel = 2 if encoding == "depth_u16_le" else 1
        size = width * height * channels * bytes_per_channel
        value = self._random.randrange(0, 255)
        return CameraFrame(
            stream=stream,
            timestamp_ns=timestamp_ns,
            width=width,
            height=height,
            encoding=encoding,
            payload=bytes([value]) * size,
            depth_valid_ratio=depth_valid_ratio,
            sequence=sequence,
        )


def time_ns() -> int:
    return int(time() * 1_000_000_000)
