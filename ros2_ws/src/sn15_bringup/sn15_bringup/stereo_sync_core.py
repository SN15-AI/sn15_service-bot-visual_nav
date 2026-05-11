from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class StampNs:
    sec: int
    nanosec: int

    @property
    def ns(self) -> int:
        return int(self.sec) * 1_000_000_000 + int(self.nanosec)


@dataclass(frozen=True)
class StereoSyncConfig:
    max_delta_ms: float = 8.0

    def validate(self) -> None:
        if self.max_delta_ms < 0.0:
            raise ValueError("max_delta_ms must be non-negative")

    @property
    def max_delta_ns(self) -> int:
        return int(self.max_delta_ms * 1_000_000.0)


def should_pair(left_stamp: StampNs, right_stamp: StampNs, config: StereoSyncConfig) -> bool:
    config.validate()
    return abs(left_stamp.ns - right_stamp.ns) <= config.max_delta_ns
