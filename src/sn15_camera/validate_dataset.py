from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

from .dataset import RecordedDataset


@dataclass(frozen=True)
class ValidationResult:
    ok: bool
    dataset_dir: str
    problems: tuple[str, ...]


def validate_dataset(
    dataset_dir: Path,
    min_depth_valid_ratio: float = 0.18,
    min_synced_sets: int = 1,
    max_sync_skew_ms: float = 50.0,
    require_superspeed: bool = True,
    require_calibration: bool = True,
    require_feature_tracks: bool = False,
) -> ValidationResult:
    problems: list[str] = []
    manifest_path = dataset_dir / "manifest.json"
    if not manifest_path.exists():
        return ValidationResult(False, str(dataset_dir), ("missing manifest.json",))

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    capabilities = manifest.get("capabilities", {})
    health = manifest.get("health", {})
    frame_counts = manifest.get("frame_counts", {})
    metadata_files = manifest.get("metadata_files", {})

    if require_superspeed and capabilities.get("booted_usb_speed") != "UsbSpeed.SUPER":
        problems.append(f"expected UsbSpeed.SUPER, got {capabilities.get('booted_usb_speed')}")
    if not capabilities.get("has_stereo"):
        problems.append("stereo cameras are not available")
    if not capabilities.get("has_imu"):
        problems.append("IMU is not available")
    if not health.get("ok"):
        problems.append(f"health failed: {health.get('problems', [])}")

    avg_depth = health.get("avg_depth_valid_ratio")

    for stream in ("rgb", "left", "right", "depth", "imu"):
        if int(frame_counts.get(stream, 0)) <= 0:
            problems.append(f"missing recorded samples for {stream}")
    if require_feature_tracks:
        for stream in ("features_left", "features_right"):
            if int(frame_counts.get(stream, 0)) <= 0:
                problems.append(f"missing recorded samples for {stream}")

    calibration_file = metadata_files.get("calibration")
    if require_calibration:
        if not calibration_file:
            problems.append("missing calibration metadata entry")
        elif not (dataset_dir / str(calibration_file)).exists():
            problems.append(f"missing calibration file: {calibration_file}")

    try:
        report = RecordedDataset(dataset_dir).report()
    except (FileNotFoundError, KeyError, ValueError, json.JSONDecodeError) as exc:
        problems.append(f"dataset replay failed: {exc}")
    else:
        if avg_depth is None:
            avg_depth = report.avg_depth_valid_ratio
        if avg_depth is None:
            problems.append("missing average depth valid ratio")
        elif float(avg_depth) < min_depth_valid_ratio:
            problems.append(f"average depth valid ratio too low: {avg_depth}")
        if report.synced_sets < min_synced_sets:
            problems.append(f"not enough synchronized frame sets: {report.synced_sets}")
        if report.max_sync_skew_ms is None:
            problems.append("missing synchronization skew metric")
        elif report.max_sync_skew_ms > max_sync_skew_ms:
            problems.append(f"sync skew too high: {report.max_sync_skew_ms:.3f} ms")
        if require_feature_tracks:
            for stream in ("features_left", "features_right"):
                avg = report.avg_tracked_features.get(stream)
                if avg is None:
                    problems.append(f"missing feature track stream: {stream}")
                elif avg < 20.0:
                    problems.append(f"too few tracked features on {stream}: {avg:.1f}")

    return ValidationResult(not problems, str(dataset_dir), tuple(problems))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate a recorded SN15 OAK-D dataset.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--min-depth-valid-ratio", type=float, default=0.18)
    parser.add_argument("--min-synced-sets", type=int, default=1)
    parser.add_argument("--max-sync-skew-ms", type=float, default=50.0)
    parser.add_argument("--allow-non-superspeed", action="store_true")
    parser.add_argument("--allow-missing-calibration", action="store_true")
    parser.add_argument("--require-feature-tracks", action="store_true")
    args = parser.parse_args(argv)

    result = validate_dataset(
        args.dataset_dir,
        min_depth_valid_ratio=args.min_depth_valid_ratio,
        min_synced_sets=args.min_synced_sets,
        max_sync_skew_ms=args.max_sync_skew_ms,
        require_superspeed=not args.allow_non_superspeed,
        require_calibration=not args.allow_missing_calibration,
        require_feature_tracks=args.require_feature_tracks,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
