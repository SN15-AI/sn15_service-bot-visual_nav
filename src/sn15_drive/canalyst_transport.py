from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Protocol


@dataclass(frozen=True)
class CanFrame:
    can_id: int
    data: bytes
    extended: bool = False
    remote: bool = False

    def __post_init__(self) -> None:
        if self.can_id < 0:
            raise ValueError("CAN ID must be non-negative")
        if self.extended:
            if self.can_id > 0x1FFFFFFF:
                raise ValueError("extended CAN ID must be <= 0x1fffffff")
        elif self.can_id > 0x7FF:
            raise ValueError("standard CAN ID must be <= 0x7ff")
        if len(self.data) > 8:
            raise ValueError("CAN frame data must be at most 8 bytes")


@dataclass(frozen=True)
class CanalystTransportConfig:
    device_index: int = 0
    channel: int = 0
    bitrate: int = 500_000
    flush_timeout_s: float | None = None

    def __post_init__(self) -> None:
        if self.channel not in (0, 1):
            raise ValueError("CANalyst-II channel must be 0 or 1")
        if self.device_index < 0:
            raise ValueError("device_index must be non-negative")
        if self.bitrate <= 0:
            raise ValueError("bitrate must be positive")
        if self.flush_timeout_s is not None and self.flush_timeout_s < 0:
            raise ValueError("flush_timeout_s must be non-negative")


class CanalystDeviceLike(Protocol):
    def init(self, channel: int, bitrate: int | None = None, timing0: int | None = None, timing1: int | None = None, start: bool = True) -> None:
        ...

    def send(self, channel: int, messages: Any, flush_timeout: float | None = None) -> bool | None:
        ...

    def receive(self, channel: int) -> list[Any]:
        ...

    def stop(self, channel: int) -> None:
        ...


class CanalystTransport:
    """Small CANalyst-II transport boundary.

    Construction is side-effect free. USB is acquired only by ``open()``, which lets
    tests and safety checks build the backend without touching hardware.
    """

    def __init__(
        self,
        config: CanalystTransportConfig | None = None,
        device_factory: Callable[..., CanalystDeviceLike] | None = None,
        message_factory: Callable[..., Any] | None = None,
    ) -> None:
        self.config = config or CanalystTransportConfig()
        self._device_factory = device_factory
        self._message_factory = message_factory
        self._device: CanalystDeviceLike | None = None
        self._opened = False

    @property
    def opened(self) -> bool:
        return self._opened

    def open(self) -> None:
        if self._opened:
            return
        device_factory, message_factory = self._load_factories()
        self._device_factory = device_factory
        self._message_factory = message_factory
        self._device = device_factory(device_index=self.config.device_index)
        self._device.init(self.config.channel, bitrate=self.config.bitrate, start=True)
        self._opened = True

    def send_frame(self, frame: CanFrame) -> bool | None:
        if not self._opened or self._device is None or self._message_factory is None:
            raise RuntimeError("CANalyst transport is not open")
        data = tuple(frame.data) + (0,) * (8 - len(frame.data))
        message = self._message_factory(
            can_id=frame.can_id,
            remote=frame.remote,
            extended=frame.extended,
            data_len=len(frame.data),
            data=data,
        )
        if self.config.flush_timeout_s is None:
            return self._device.send(self.config.channel, [message])
        return self._device.send(self.config.channel, [message], flush_timeout=self.config.flush_timeout_s)

    def receive_frames(self) -> list[CanFrame]:
        if not self._opened or self._device is None:
            raise RuntimeError("CANalyst transport is not open")
        frames = []
        for message in self._device.receive(self.config.channel):
            data_len = int(message.data_len)
            frames.append(
                CanFrame(
                    can_id=int(message.can_id),
                    data=bytes(message.data[:data_len]),
                    extended=bool(message.extended),
                    remote=bool(message.remote),
                )
            )
        return frames

    def close(self) -> None:
        if self._device is not None and self._opened:
            self._device.stop(self.config.channel)
        self._opened = False
        self._device = None

    def __enter__(self) -> "CanalystTransport":
        self.open()
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.close()

    def _load_factories(self) -> tuple[Callable[..., CanalystDeviceLike], Callable[..., Any]]:
        if self._device_factory is not None and self._message_factory is not None:
            return self._device_factory, self._message_factory
        try:
            import canalystii
        except ImportError as exc:
            raise RuntimeError("canalystii is not installed") from exc
        return canalystii.CanalystDevice, canalystii.Message
