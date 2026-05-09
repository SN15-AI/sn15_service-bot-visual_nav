from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from statistics import mean

import numpy as np


@dataclass(frozen=True)
class RecordedFrame:
    stream: str
    timestamp_ns: int
    sequence: int
    width: int
    height: int
    encoding: str
    metadata_path: str
    payload_path: str
    depth_valid_ratio: float | None = None


@dataclass(frozen=True)
class SyncedFrameSet:
    timestamp_ns: int
    rgb: RecordedFrame
    left: RecordedFrame | None
    right: RecordedFrame | None
    depth: RecordedFrame | None
    max_skew_ms: float


@dataclass(frozen=True)
class DatasetReport:
    dataset_dir: str
    stream_counts: dict[str, int]
    duration_s: float
    avg_rgb_hz: float
    synced_sets: int
    avg_sync_skew_ms: float | None
    max_sync_skew_ms: float | None
    avg_depth_valid_ratio: float | None
    min_depth_valid_ratio: float | None
    manifest_health_ok: bool
    avg_tracked_features: dict[str, float]


class RecordedDataset:
    def __init__(self, dataset_dir: Path) -> None:
        self.dataset_dir = dataset_dir
        self.manifest = _load_json(dataset_dir / "manifest.json")
        self.streams = {
            stream: self._load_stream(stream)
            for stream in ("rgb", "left", "right", "depth")
            if (dataset_dir / stream).exists()
        }
        self.imu_samples = self._load_imu()
        self.feature_tracks = self._load_feature_tracks()

    def synced_frames(self, tolerance_ms: float = 35.0) -> list[SyncedFrameSet]:
        rgb_frames = self.streams.get("rgb", [])
        synced: list[SyncedFrameSet] = []
        for rgb in rgb_frames:
            left = self._nearest("left", rgb.timestamp_ns, tolerance_ms)
            right = self._nearest("right", rgb.timestamp_ns, tolerance_ms)
            depth = self._nearest("depth", rgb.timestamp_ns, tolerance_ms)
            candidates = [frame for frame in (left, right, depth) if frame is not None]
            if not candidates:
                continue
            skew_ms = max(abs(frame.timestamp_ns - rgb.timestamp_ns) for frame in candidates) / 1_000_000.0
            synced.append(
                SyncedFrameSet(
                    timestamp_ns=rgb.timestamp_ns,
                    rgb=rgb,
                    left=left,
                    right=right,
                    depth=depth,
                    max_skew_ms=skew_ms,
                )
            )
        return synced

    def report(self, tolerance_ms: float = 35.0) -> DatasetReport:
        synced = self.synced_frames(tolerance_ms=tolerance_ms)
        rgb_frames = self.streams.get("rgb", [])
        timestamps = [frame.timestamp_ns for frame in rgb_frames]
        duration_s = (max(timestamps) - min(timestamps)) / 1_000_000_000.0 if len(timestamps) > 1 else 0.0
        avg_rgb_hz = (len(timestamps) - 1) / duration_s if duration_s > 0.0 else 0.0
        depth_ratios = self._depth_valid_ratios()
        skews = [frame_set.max_skew_ms for frame_set in synced]

        return DatasetReport(
            dataset_dir=str(self.dataset_dir),
            stream_counts={stream: len(frames) for stream, frames in self.streams.items()} | {"imu": len(self.imu_samples)},
            duration_s=duration_s,
            avg_rgb_hz=avg_rgb_hz,
            synced_sets=len(synced),
            avg_sync_skew_ms=mean(skews) if skews else None,
            max_sync_skew_ms=max(skews) if skews else None,
            avg_depth_valid_ratio=mean(depth_ratios) if depth_ratios else None,
            min_depth_valid_ratio=min(depth_ratios) if depth_ratios else None,
            manifest_health_ok=bool(self.manifest.get("health", {}).get("ok")),
            avg_tracked_features=self._avg_tracked_features(),
        )

    def load_depth_mm(self, frame: RecordedFrame) -> np.ndarray:
        if frame.encoding != "depth_u16_le":
            raise ValueError(f"not a depth frame: {frame.encoding}")
        raw = Path(frame.payload_path).read_bytes()
        return np.frombuffer(raw, dtype="<u2").reshape((frame.height, frame.width))

    def _load_stream(self, stream: str) -> list[RecordedFrame]:
        stream_dir = self.dataset_dir / stream
        frames: list[RecordedFrame] = []
        for metadata_path in sorted(stream_dir.glob("*.json")):
            metadata = _load_json(metadata_path)
            payload_path = stream_dir / str(metadata["payload_file"])
            frames.append(
                RecordedFrame(
                    stream=stream,
                    timestamp_ns=int(metadata["timestamp_ns"]),
                    sequence=int(metadata["sequence"]),
                    width=int(metadata["width"]),
                    height=int(metadata["height"]),
                    encoding=str(metadata["encoding"]),
                    metadata_path=str(metadata_path),
                    payload_path=str(payload_path),
                    depth_valid_ratio=metadata.get("depth_valid_ratio"),
                )
            )
        return sorted(frames, key=lambda frame: frame.timestamp_ns)

    def _load_imu(self) -> list[dict[str, object]]:
        imu_path = self.dataset_dir / "imu.jsonl"
        if not imu_path.exists():
            return []
        return [json.loads(line) for line in imu_path.read_text(encoding="utf-8").splitlines() if line.strip()]

    def _load_feature_tracks(self) -> dict[str, list[dict[str, object]]]:
        tracks: dict[str, list[dict[str, object]]] = {}
        for path in sorted(self.dataset_dir.glob("features_*.jsonl")):
            tracks[path.stem] = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
        return tracks

    def _nearest(self, stream: str, timestamp_ns: int, tolerance_ms: float) -> RecordedFrame | None:
        tolerance_ns = int(tolerance_ms * 1_000_000)
        frames = self.streams.get(stream, [])
        nearest: RecordedFrame | None = None
        nearest_delta: int | None = None
        for frame in frames:
            delta = abs(frame.timestamp_ns - timestamp_ns)
            if nearest_delta is None or delta < nearest_delta:
                nearest = frame
                nearest_delta = delta
        if nearest is None or nearest_delta is None or nearest_delta > tolerance_ns:
            return None
        return nearest

    def _depth_valid_ratios(self) -> list[float]:
        ratios: list[float] = []
        for frame in self.streams.get("depth", []):
            if frame.depth_valid_ratio is not None:
                ratios.append(float(frame.depth_valid_ratio))
                continue
            depth = self.load_depth_mm(frame)
            ratios.append(float(np.count_nonzero(depth)) / float(depth.size))
        return ratios

    def _avg_tracked_features(self) -> dict[str, float]:
        averages: dict[str, float] = {}
        for stream, samples in self.feature_tracks.items():
            if not samples:
                averages[stream] = 0.0
                continue
            counts = [len(sample.get("features", [])) for sample in samples]
            averages[stream] = mean(counts)
        return averages


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay/index an SN15 recorded OAK-D dataset.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--sync-tolerance-ms", type=float, default=35.0)
    args = parser.parse_args(argv)

    dataset = RecordedDataset(args.dataset_dir)
    report = dataset.report(tolerance_ms=args.sync_tolerance_ms)
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0 if report.manifest_health_ok and report.synced_sets > 0 else 2


def _load_json(path: Path) -> dict[str, object]:
    return json.loads(path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    raise SystemExit(main())
