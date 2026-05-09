from __future__ import annotations

from dataclasses import dataclass, field
from time import time

from .streams import CameraFrame, FeatureTrackSample, ImuSample


@dataclass(frozen=True)
class CameraHealthStatus:
    ok: bool
    frame_counts: dict[str, int]
    dropped_frames: dict[str, int]
    last_frame_age_s: dict[str, float]
    min_depth_valid_ratio: float | None
    avg_depth_valid_ratio: float | None
    problems: tuple[str, ...]


@dataclass
class _StreamState:
    count: int = 0
    last_sequence: int | None = None
    last_seen_s: float = field(default_factory=time)


class CameraHealthMonitor:
    def __init__(
        self,
        max_frame_age_s: float,
        min_depth_valid_ratio: float,
        required_streams: tuple[str, ...] = ("rgb", "left", "right", "depth", "imu"),
    ) -> None:
        self.max_frame_age_s = max_frame_age_s
        self.min_depth_valid_ratio = min_depth_valid_ratio
        self.required_streams = required_streams
        self._streams = {stream: _StreamState() for stream in required_streams}
        self._dropped = {stream: 0 for stream in required_streams}
        self._depth_ratios: list[float] = []

    def observe(self, sample: CameraFrame | ImuSample | FeatureTrackSample) -> None:
        stream = sample.stream if isinstance(sample, (CameraFrame, FeatureTrackSample)) else "imu"
        if stream not in self._streams:
            self._streams[stream] = _StreamState()
            self._dropped[stream] = 0

        state = self._streams[stream]
        if state.last_sequence is not None and sample.sequence > state.last_sequence + 1:
            self._dropped[stream] += sample.sequence - state.last_sequence - 1
        state.last_sequence = sample.sequence
        state.count += 1
        state.last_seen_s = time()

        if isinstance(sample, CameraFrame) and sample.stream == "depth" and sample.depth_valid_ratio is not None:
            self._depth_ratios.append(sample.depth_valid_ratio)

    def status(self, include_stale: bool = True) -> CameraHealthStatus:
        now = time()
        frame_counts = {stream: state.count for stream, state in self._streams.items()}
        ages = {stream: now - state.last_seen_s for stream, state in self._streams.items()}
        problems: list[str] = []
        for stream in self.required_streams:
            if frame_counts.get(stream, 0) == 0:
                problems.append(f"missing stream: {stream}")
            elif include_stale and ages.get(stream, 0.0) > self.max_frame_age_s:
                problems.append(f"stale stream: {stream}")

        min_depth = min(self._depth_ratios) if self._depth_ratios else None
        avg_depth = sum(self._depth_ratios) / len(self._depth_ratios) if self._depth_ratios else None
        if "depth" in self.required_streams and min_depth is None:
            problems.append("missing depth validity metric")
        elif avg_depth is not None and avg_depth < self.min_depth_valid_ratio:
            problems.append(f"low average depth valid ratio: {avg_depth:.3f}")

        dropped = dict(self._dropped)
        for stream, count in dropped.items():
            if stream != "imu" and count > 0:
                problems.append(f"dropped frames on {stream}: {count}")

        return CameraHealthStatus(
            ok=not problems,
            frame_counts=frame_counts,
            dropped_frames=dropped,
            last_frame_age_s=ages,
            min_depth_valid_ratio=min_depth,
            avg_depth_valid_ratio=avg_depth,
            problems=tuple(problems),
        )
