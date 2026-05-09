from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from statistics import median
from typing import Iterable

import numpy as np

from sn15_camera.dataset import RecordedDataset, RecordedFrame
from sn15_mapping.depth_projector import intrinsics_for_depth
from sn15_navigation.geometry import Point2D, normalize_angle


@dataclass(frozen=True)
class VisualOdometryConfig:
    feature_stream: str = "features_left"
    min_matches: int = 16
    min_inliers: int = 10
    max_match_residual_m: float = 0.18
    max_step_translation_m: float = 0.45
    min_depth_m: float = 0.35
    max_depth_m: float = 5.0
    depth_lookup_radius_px: int = 2


@dataclass(frozen=True)
class VisualPose:
    timestamp_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    quality: str
    matched_features: int
    inlier_features: int
    median_residual_m: float | None


@dataclass(frozen=True)
class VisualOdometryReport:
    dataset_dir: str
    feature_stream: str
    poses: int
    successful_steps: int
    rejected_steps: int
    avg_matches: float
    avg_inliers: float
    trajectory_length_m: float
    loop_error_m: float | None


def estimate_visual_trajectory(
    dataset: RecordedDataset,
    config: VisualOdometryConfig | None = None,
) -> tuple[list[VisualPose], VisualOdometryReport]:
    cfg = config or VisualOdometryConfig()
    samples = sorted(dataset.feature_tracks.get(cfg.feature_stream, []), key=lambda item: int(item["timestamp_ns"]))
    if not samples:
        poses = [VisualPose(0.0, 0.0, 0.0, 0.0, "missing_features", 0, 0, None)]
        return poses, _report(dataset, cfg, poses, successful_steps=0, rejected_steps=0)

    first_time = _time_s(samples[0])
    poses = [VisualPose(first_time, 0.0, 0.0, 0.0, "init", 0, 0, None)]
    successful_steps = 0
    rejected_steps = 0

    for prev_sample, curr_sample in zip(samples, samples[1:]):
        prev_pose = poses[-1]
        yaw_delta = _integrate_imu_yaw(dataset.imu_samples, int(prev_sample["timestamp_ns"]), int(curr_sample["timestamp_ns"]))
        yaw = normalize_angle(prev_pose.yaw_rad + yaw_delta)
        step = _estimate_step(dataset, prev_sample, curr_sample, prev_pose.yaw_rad, yaw, cfg)
        if step is None:
            poses.append(
                VisualPose(
                    timestamp_s=_time_s(curr_sample),
                    x_m=prev_pose.x_m,
                    y_m=prev_pose.y_m,
                    yaw_rad=yaw,
                    quality="rejected",
                    matched_features=_matched_count(prev_sample, curr_sample),
                    inlier_features=0,
                    median_residual_m=None,
                )
            )
            rejected_steps += 1
            continue

        dx, dy, matched, inliers, residual = step
        step_norm = math.hypot(dx, dy)
        if step_norm > cfg.max_step_translation_m or inliers < cfg.min_inliers:
            poses.append(
                VisualPose(
                    timestamp_s=_time_s(curr_sample),
                    x_m=prev_pose.x_m,
                    y_m=prev_pose.y_m,
                    yaw_rad=yaw,
                    quality="rejected",
                    matched_features=matched,
                    inlier_features=inliers,
                    median_residual_m=residual,
                )
            )
            rejected_steps += 1
            continue

        poses.append(
            VisualPose(
                timestamp_s=_time_s(curr_sample),
                x_m=prev_pose.x_m + dx,
                y_m=prev_pose.y_m + dy,
                yaw_rad=yaw,
                quality="ok",
                matched_features=matched,
                inlier_features=inliers,
                median_residual_m=residual,
            )
        )
        successful_steps += 1

    return poses, _report(dataset, cfg, poses, successful_steps=successful_steps, rejected_steps=rejected_steps)


def resample_visual_poses(poses: list[VisualPose], query_times_s: Iterable[float]):
    from sn15_mapping.survey_mapper import Pose2D

    query_times = sorted(float(value) for value in query_times_s)
    if not query_times:
        return []
    if not poses:
        return [Pose2D(timestamp_s=t, x_m=0.0, y_m=0.0, yaw_rad=0.0) for t in query_times]
    poses = sorted(poses, key=lambda pose: pose.timestamp_s)
    result: list[Pose2D] = []
    idx = 0
    for query_time in query_times:
        while idx + 1 < len(poses) and poses[idx + 1].timestamp_s < query_time:
            idx += 1
        if idx + 1 >= len(poses):
            pose = poses[-1]
            result.append(Pose2D(query_time, pose.x_m, pose.y_m, pose.yaw_rad))
            continue
        a = poses[idx]
        b = poses[idx + 1]
        span = max(1e-9, b.timestamp_s - a.timestamp_s)
        ratio = min(1.0, max(0.0, (query_time - a.timestamp_s) / span))
        yaw_delta = normalize_angle(b.yaw_rad - a.yaw_rad)
        result.append(
            Pose2D(
                timestamp_s=query_time,
                x_m=a.x_m + (b.x_m - a.x_m) * ratio,
                y_m=a.y_m + (b.y_m - a.y_m) * ratio,
                yaw_rad=normalize_angle(a.yaw_rad + yaw_delta * ratio),
            )
        )
    return result


def write_visual_odometry(dataset_dir: Path, output_dir: Path | None = None, config: VisualOdometryConfig | None = None) -> VisualOdometryReport:
    dataset = RecordedDataset(dataset_dir)
    poses, report = estimate_visual_trajectory(dataset, config)
    target = output_dir or (dataset_dir / "visual_odometry")
    target.mkdir(parents=True, exist_ok=True)
    (target / "visual_trajectory.json").write_text(json.dumps([asdict(pose) for pose in poses], indent=2), encoding="utf-8")
    (target / "visual_odometry_report.json").write_text(json.dumps(asdict(report), indent=2, sort_keys=True), encoding="utf-8")
    return report


def _estimate_step(
    dataset: RecordedDataset,
    prev_sample: dict[str, object],
    curr_sample: dict[str, object],
    prev_yaw: float,
    curr_yaw: float,
    cfg: VisualOdometryConfig,
) -> tuple[float, float, int, int, float] | None:
    prev_depth_frame = _nearest_depth_frame(dataset, int(prev_sample["timestamp_ns"]))
    curr_depth_frame = _nearest_depth_frame(dataset, int(curr_sample["timestamp_ns"]))
    camera_stream = "left" if cfg.feature_stream.endswith("left") else "right"
    prev_feature_frame = _nearest_frame(dataset, camera_stream, int(prev_sample["timestamp_ns"]))
    curr_feature_frame = _nearest_frame(dataset, camera_stream, int(curr_sample["timestamp_ns"]))
    if prev_depth_frame is None or curr_depth_frame is None or prev_feature_frame is None or curr_feature_frame is None:
        return None

    prev_depth = dataset.load_depth_mm(prev_depth_frame)
    curr_depth = dataset.load_depth_mm(curr_depth_frame)
    prev_intrinsics = intrinsics_for_depth(dataset, prev_depth_frame)
    curr_intrinsics = intrinsics_for_depth(dataset, curr_depth_frame)
    prev_features = _features_by_id(prev_sample)
    curr_features = _features_by_id(curr_sample)
    deltas: list[Point2D] = []

    for feature_id in sorted(prev_features.keys() & curr_features.keys()):
        prev_point = _feature_ground_point(prev_features[feature_id], prev_feature_frame, prev_depth_frame, prev_depth, prev_intrinsics, cfg)
        curr_point = _feature_ground_point(curr_features[feature_id], curr_feature_frame, curr_depth_frame, curr_depth, curr_intrinsics, cfg)
        if prev_point is None or curr_point is None:
            continue
        prev_global = _rotate(prev_point, prev_yaw)
        curr_global = _rotate(curr_point, curr_yaw)
        deltas.append(Point2D(prev_global.x - curr_global.x, prev_global.y - curr_global.y))

    matched = len(deltas)
    if matched < cfg.min_matches:
        return None

    med_dx = median(point.x for point in deltas)
    med_dy = median(point.y for point in deltas)
    residuals = [math.hypot(point.x - med_dx, point.y - med_dy) for point in deltas]
    inlier_deltas = [point for point, residual in zip(deltas, residuals) if residual <= cfg.max_match_residual_m]
    if len(inlier_deltas) < cfg.min_inliers:
        return med_dx, med_dy, matched, len(inlier_deltas), median(residuals)

    dx = median(point.x for point in inlier_deltas)
    dy = median(point.y for point in inlier_deltas)
    inlier_residuals = [math.hypot(point.x - dx, point.y - dy) for point in inlier_deltas]
    return dx, dy, matched, len(inlier_deltas), median(inlier_residuals)


def _feature_ground_point(
    feature: dict[str, object],
    feature_frame: RecordedFrame,
    depth_frame: RecordedFrame,
    depth_mm: np.ndarray,
    intrinsics,
    cfg: VisualOdometryConfig,
) -> Point2D | None:
    scale_x = depth_frame.width / float(feature_frame.width)
    scale_y = depth_frame.height / float(feature_frame.height)
    u = int(round(float(feature["x"]) * scale_x))
    v = int(round(float(feature["y"]) * scale_y))
    depth_m = _depth_at(depth_mm, u, v, cfg)
    if depth_m is None:
        return None
    lateral = (u - intrinsics.cx) * depth_m / intrinsics.fx
    forward = depth_m
    return Point2D(forward, lateral)


def _depth_at(depth_mm: np.ndarray, u: int, v: int, cfg: VisualOdometryConfig) -> float | None:
    h, w = depth_mm.shape[:2]
    if u < 0 or v < 0 or u >= w or v >= h:
        return None
    values: list[float] = []
    r = cfg.depth_lookup_radius_px
    for y in range(max(0, v - r), min(h, v + r + 1)):
        for x in range(max(0, u - r), min(w, u + r + 1)):
            depth_m = float(depth_mm[y, x]) / 1000.0
            if cfg.min_depth_m <= depth_m <= cfg.max_depth_m:
                values.append(depth_m)
    if not values:
        return None
    return median(values)


def _integrate_imu_yaw(imu_samples: list[dict[str, object]], start_ns: int, stop_ns: int) -> float:
    samples = [sample for sample in imu_samples if start_ns <= int(sample["timestamp_ns"]) <= stop_ns]
    if len(samples) < 2:
        return 0.0
    yaw = 0.0
    samples = sorted(samples, key=lambda sample: int(sample["timestamp_ns"]))
    for a, b in zip(samples, samples[1:]):
        dt = (int(b["timestamp_ns"]) - int(a["timestamp_ns"])) / 1_000_000_000.0
        gyro_a = a.get("gyro_radps", (0.0, 0.0, 0.0))
        gyro_b = b.get("gyro_radps", (0.0, 0.0, 0.0))
        yaw += 0.5 * (float(gyro_a[2]) + float(gyro_b[2])) * max(0.0, dt)
    return yaw


def _nearest_depth_frame(dataset: RecordedDataset, timestamp_ns: int, tolerance_ms: float = 80.0) -> RecordedFrame | None:
    return _nearest_frame(dataset, "depth", timestamp_ns, tolerance_ms=tolerance_ms)


def _nearest_frame(dataset: RecordedDataset, stream: str, timestamp_ns: int, tolerance_ms: float = 80.0) -> RecordedFrame | None:
    tolerance_ns = int(tolerance_ms * 1_000_000)
    nearest: RecordedFrame | None = None
    nearest_delta: int | None = None
    for frame in dataset.streams.get(stream, []):
        delta = abs(frame.timestamp_ns - timestamp_ns)
        if nearest_delta is None or delta < nearest_delta:
            nearest = frame
            nearest_delta = delta
    if nearest is None or nearest_delta is None or nearest_delta > tolerance_ns:
        return None
    return nearest


def _features_by_id(sample: dict[str, object]) -> dict[int, dict[str, object]]:
    return {int(feature["id"]): feature for feature in sample.get("features", []) if int(feature.get("id", -1)) >= 0}


def _matched_count(prev_sample: dict[str, object], curr_sample: dict[str, object]) -> int:
    return len(set(_features_by_id(prev_sample)) & set(_features_by_id(curr_sample)))


def _rotate(point: Point2D, yaw: float) -> Point2D:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return Point2D(point.x * c - point.y * s, point.x * s + point.y * c)


def _time_s(sample: dict[str, object]) -> float:
    return int(sample["timestamp_ns"]) / 1_000_000_000.0


def _trajectory_length(poses: list[VisualPose]) -> float:
    return sum(math.hypot(b.x_m - a.x_m, b.y_m - a.y_m) for a, b in zip(poses, poses[1:]))


def _report(
    dataset: RecordedDataset,
    cfg: VisualOdometryConfig,
    poses: list[VisualPose],
    *,
    successful_steps: int,
    rejected_steps: int,
) -> VisualOdometryReport:
    matched = [pose.matched_features for pose in poses if pose.quality != "init"]
    inliers = [pose.inlier_features for pose in poses if pose.quality != "init"]
    loop_error = math.hypot(poses[-1].x_m - poses[0].x_m, poses[-1].y_m - poses[0].y_m) if len(poses) > 1 else None
    return VisualOdometryReport(
        dataset_dir=str(dataset.dataset_dir),
        feature_stream=cfg.feature_stream,
        poses=len(poses),
        successful_steps=successful_steps,
        rejected_steps=rejected_steps,
        avg_matches=float(sum(matched) / len(matched)) if matched else 0.0,
        avg_inliers=float(sum(inliers) / len(inliers)) if inliers else 0.0,
        trajectory_length_m=_trajectory_length(poses),
        loop_error_m=loop_error,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Estimate an offline visual-inertial pose track from OAK feature tracks, depth, and IMU.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--feature-stream", choices=("features_left", "features_right"), default="features_left")
    parser.add_argument("--min-matches", type=int, default=16)
    parser.add_argument("--min-inliers", type=int, default=10)
    args = parser.parse_args(argv)

    report = write_visual_odometry(
        args.dataset_dir,
        args.output,
        VisualOdometryConfig(feature_stream=args.feature_stream, min_matches=args.min_matches, min_inliers=args.min_inliers),
    )
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0 if report.successful_steps > 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
