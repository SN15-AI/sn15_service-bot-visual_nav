from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class CameraInfoSanitizerConfig:
    max_distortion_coefficients: int = 8
    distortion_model: str = ""

    def validate(self) -> None:
        if self.max_distortion_coefficients < 0:
            raise ValueError("max_distortion_coefficients must be non-negative")


def sanitized_distortion(
    coefficients: list[float] | tuple[float, ...],
    config: CameraInfoSanitizerConfig,
) -> tuple[float, ...]:
    config.validate()
    return tuple(float(value) for value in coefficients[: config.max_distortion_coefficients])
