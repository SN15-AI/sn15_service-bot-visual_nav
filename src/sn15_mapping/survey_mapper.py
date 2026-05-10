from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import numpy as np
from PIL import Image, ImageDraw

from sn15_camera.dataset import RecordedDataset, RecordedFrame
from sn15_mapping.depth_projector import DepthProjectionConfig, DepthToGridProjector, intrinsics_for_depth
from sn15_navigation.geometry import Point2D
from sn15_navigation.occupancy_grid import OCCUPIED, GridCell, OccupancyGrid
from sn15_vslam.backends import BackendQualityGate, estimate_isaac_pose_track, resample_pose_samples


@dataclass(frozen=True)
class Pose2D:
    timestamp_s: float
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class TeleopCommandSample:
    timestamp_s: float
    linear_mps: float
    angular_radps: float


@dataclass(frozen=True)
class SurveyMapReport:
    dataset_dir: str
    output_dir: str
    processed_depth_frames: int
    occupied_points: int
    map_width_px: int
    map_height_px: int
    resolution_m: float
    trajectory_duration_s: float
    trajectory_length_m: float
    estimated_loop_closure_error_m: float | None
    trajectory_source: str
    visual_successful_steps: int | None = None
    visual_rejected_steps: int | None = None
    visual_avg_inliers: float | None = None
    pose_backend_reason: str | None = None
    clean_navigation_map: str | None = None
    debug_overlay_map: str | None = None


def load_teleop_commands(dataset_dir: Path) -> list[TeleopCommandSample]:
    path = dataset_dir / "teleop_commands.jsonl"
    if not path.exists():
        return []
    samples: list[TeleopCommandSample] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        raw = json.loads(line)
        samples.append(
            TeleopCommandSample(
                timestamp_s=float(raw["wall_time_s"]),
                linear_mps=float(raw["linear_mps"]),
                angular_radps=float(raw["angular_radps"]),
            )
        )
    return sorted(samples, key=lambda sample: sample.timestamp_s)


def integrate_teleop_trajectory(commands: list[TeleopCommandSample], query_times_s: Iterable[float]) -> list[Pose2D]:
    query_times = sorted(float(value) for value in query_times_s)
    if not query_times:
        return []
    if not commands:
        return [Pose2D(timestamp_s=t, x_m=0.0, y_m=0.0, yaw_rad=0.0) for t in query_times]

    command_index = 0
    linear = 0.0
    angular = 0.0
    pose = Pose2D(timestamp_s=min(query_times[0], commands[0].timestamp_s), x_m=0.0, y_m=0.0, yaw_rad=0.0)
    poses: list[Pose2D] = []

    for query_time in query_times:
        while command_index < len(commands) and commands[command_index].timestamp_s <= query_time:
            pose = _advance_pose(pose, commands[command_index].timestamp_s, linear, angular)
            linear = commands[command_index].linear_mps
            angular = commands[command_index].angular_radps
            command_index += 1
        pose = _advance_pose(pose, query_time, linear, angular)
        poses.append(pose)
    return poses


def build_floor_map(
    dataset_dir: Path,
    output_dir: Path,
    *,
    max_frames: int = 500,
    frame_stride: int = 6,
    map_resolution_m: float = 0.05,
    local_projection_config: DepthProjectionConfig | None = None,
    pose_quality_gate: BackendQualityGate | None = None,
    pose_samples: list[Pose2D] | None = None,
    pose_source_name: str = "precomputed_pose_json",
) -> SurveyMapReport:
    dataset = RecordedDataset(dataset_dir)
    depth_frames = dataset.streams.get("depth", [])
    if not depth_frames:
        raise ValueError("survey dataset has no depth frames")
    selected_frames = depth_frames[:: max(1, frame_stride)][:max_frames]
    frame_times = [frame.timestamp_ns / 1_000_000_000.0 for frame in selected_frames]
    backend_result = None
    if pose_samples is None:
        backend_result = _select_trajectory(dataset_dir, output_dir, pose_quality_gate)
        if not backend_result.usable:
            raise RuntimeError(f"Isaac ROS Visual SLAM pose is required: {backend_result.reason}")
        pose_samples = backend_result.poses
        pose_source_name = backend_result.backend
    poses = resample_pose_samples(pose_samples, frame_times)
    projector = DepthToGridProjector(local_projection_config or DepthProjectionConfig(sample_stride=8, inflation_radius_m=0.15))

    occupied_points: list[Point2D] = []
    occupied_batches: list[tuple[Pose2D, list[Point2D]]] = []
    for frame, pose in zip(selected_frames, poses):
        depth = dataset.load_depth_mm(frame)
        intrinsics = intrinsics_for_depth(dataset, frame)
        local_grid, _ = projector.project(depth, intrinsics)
        frame_points = _global_occupied_points(local_grid, pose)
        occupied_points.extend(frame_points)
        occupied_batches.append((pose, frame_points))

    output_dir.mkdir(parents=True, exist_ok=True)
    image, report_dims = render_navigation_map(occupied_batches, poses, map_resolution_m=map_resolution_m)
    debug_image, _ = render_floor_map(occupied_points, poses, map_resolution_m=map_resolution_m)
    image_path = output_dir / "floor_map.png"
    debug_path = output_dir / "floor_map_debug.png"
    image.save(image_path)
    debug_image.save(debug_path)

    trajectory_length = _trajectory_length(poses)
    loop_error = math.hypot(poses[-1].x_m - poses[0].x_m, poses[-1].y_m - poses[0].y_m) if len(poses) > 1 else None
    report = SurveyMapReport(
        dataset_dir=str(dataset_dir),
        output_dir=str(output_dir),
        processed_depth_frames=len(selected_frames),
        occupied_points=len(occupied_points),
        map_width_px=report_dims[0],
        map_height_px=report_dims[1],
        resolution_m=map_resolution_m,
        trajectory_duration_s=(frame_times[-1] - frame_times[0]) if len(frame_times) > 1 else 0.0,
        trajectory_length_m=trajectory_length,
        estimated_loop_closure_error_m=loop_error,
        trajectory_source=pose_source_name,
        visual_successful_steps=_int_metric(backend_result.metrics, "successful_steps") if backend_result is not None else None,
        visual_rejected_steps=_int_metric(backend_result.metrics, "rejected_steps") if backend_result is not None else None,
        visual_avg_inliers=_float_metric(backend_result.metrics, "avg_inliers") if backend_result is not None else None,
        pose_backend_reason=backend_result.reason if backend_result is not None else "reused precomputed pose trajectory",
        clean_navigation_map=str(image_path),
        debug_overlay_map=str(debug_path),
    )
    (output_dir / "floor_map_report.json").write_text(json.dumps(asdict(report), indent=2, sort_keys=True), encoding="utf-8")
    (output_dir / "trajectory.json").write_text(json.dumps([asdict(pose) for pose in poses], indent=2), encoding="utf-8")
    return report


def _select_trajectory(dataset_dir: Path, output_dir: Path, pose_quality_gate: BackendQualityGate | None):
    backend_dir = output_dir / "pose_backends"
    selected, _ = estimate_isaac_pose_track(
        dataset_dir,
        backend_dir,
        pose_quality_gate or BackendQualityGate(
            min_successful_steps=20,
            min_avg_inliers=20.0,
            max_rejected_fraction=0.35,
            max_loop_error_m=1.5,
            max_loop_error_ratio=0.25,
            min_trajectory_length_m=0.5,
        ),
    )
    return selected


def load_pose_track(path: Path) -> list[Pose2D]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    return [
        Pose2D(
            timestamp_s=float(item["timestamp_s"]),
            x_m=float(item["x_m"]),
            y_m=float(item["y_m"]),
            yaw_rad=float(item["yaw_rad"]),
        )
        for item in raw
    ]


def _int_metric(metrics: dict[str, object], key: str) -> int | None:
    value = metrics.get(key)
    return int(value) if value is not None else None


def _float_metric(metrics: dict[str, object], key: str) -> float | None:
    value = metrics.get(key)
    return float(value) if value is not None else None


def render_floor_map(
    occupied_points: list[Point2D],
    trajectory: list[Pose2D],
    *,
    map_resolution_m: float,
    margin_m: float = 1.0,
) -> tuple[Image.Image, tuple[int, int]]:
    points = occupied_points + [Point2D(pose.x_m, pose.y_m) for pose in trajectory]
    if not points:
        image = Image.new("RGB", (128, 128), (236, 239, 241))
        return image, image.size

    min_x = min(point.x for point in points) - margin_m
    max_x = max(point.x for point in points) + margin_m
    min_y = min(point.y for point in points) - margin_m
    max_y = max(point.y for point in points) + margin_m
    width = max(64, int(math.ceil((max_x - min_x) / map_resolution_m)))
    height = max(64, int(math.ceil((max_y - min_y) / map_resolution_m)))
    image = Image.new("RGB", (width, height), (236, 239, 241))
    draw = ImageDraw.Draw(image)

    def to_px(point: Point2D) -> tuple[int, int]:
        x = int((point.x - min_x) / map_resolution_m)
        y = height - 1 - int((point.y - min_y) / map_resolution_m)
        return x, y

    for point in occupied_points:
        x, y = to_px(point)
        if 0 <= x < width and 0 <= y < height:
            image.putpixel((x, y), (194, 43, 43))

    if len(trajectory) > 1:
        draw.line([to_px(Point2D(pose.x_m, pose.y_m)) for pose in trajectory], fill=(30, 101, 190), width=2)
    if trajectory:
        start = to_px(Point2D(trajectory[0].x_m, trajectory[0].y_m))
        end = to_px(Point2D(trajectory[-1].x_m, trajectory[-1].y_m))
        draw.ellipse((start[0] - 4, start[1] - 4, start[0] + 4, start[1] + 4), fill=(26, 143, 75))
        draw.ellipse((end[0] - 4, end[1] - 4, end[0] + 4, end[1] + 4), fill=(31, 88, 176))
    return image, (width, height)


def render_navigation_map(
    occupied_batches: list[tuple[Pose2D, list[Point2D]]],
    trajectory: list[Pose2D],
    *,
    map_resolution_m: float,
    margin_m: float = 1.0,
    free_ray_stride: int = 12,
    max_rays_per_pose: int = 220,
    robot_corridor_radius_m: float = 0.34,
) -> tuple[Image.Image, tuple[int, int]]:
    occupied_points = [point for _pose, points in occupied_batches for point in points]
    points = occupied_points + [Point2D(pose.x_m, pose.y_m) for pose in trajectory]
    if not points:
        image = Image.new("RGB", (128, 128), (172, 181, 188))
        return image, image.size

    min_x = min(point.x for point in points) - margin_m
    max_x = max(point.x for point in points) + margin_m
    min_y = min(point.y for point in points) - margin_m
    max_y = max(point.y for point in points) + margin_m
    width = max(64, int(math.ceil((max_x - min_x) / map_resolution_m)))
    height = max(64, int(math.ceil((max_y - min_y) / map_resolution_m)))
    hit_counts = np.zeros((height, width), dtype=np.uint16)
    free_counts = np.zeros((height, width), dtype=np.uint16)

    def to_cell(point: Point2D) -> tuple[int, int]:
        col = int((point.x - min_x) / map_resolution_m)
        row = int((point.y - min_y) / map_resolution_m)
        return row, col

    for pose, batch in occupied_batches:
        origin = Point2D(pose.x_m, pose.y_m)
        origin_cell = to_cell(origin)
        for point in batch:
            row, col = to_cell(point)
            if 0 <= row < height and 0 <= col < width:
                hit_counts[row, col] = min(65535, int(hit_counts[row, col]) + 1)
        if not batch:
            continue
        ray_points = batch[:: max(1, free_ray_stride)]
        if len(ray_points) > max_rays_per_pose:
            step = max(1, len(ray_points) // max_rays_per_pose)
            ray_points = ray_points[::step][:max_rays_per_pose]
        for point in ray_points:
            end_cell = to_cell(point)
            for row, col in _bresenham_cells(origin_cell, end_cell)[:-2]:
                if 0 <= row < height and 0 <= col < width:
                    free_counts[row, col] = min(65535, int(free_counts[row, col]) + 1)

    _mark_trajectory_corridor(free_counts, trajectory, to_cell, map_resolution_m, robot_corridor_radius_m)

    unknown = np.full((height, width, 3), (172, 181, 188), dtype=np.uint8)
    free_mask = (free_counts >= 1) & (hit_counts < 4)
    occupied_mask = (hit_counts >= 3) & (hit_counts >= (free_counts * 2 + 2))
    # Free evidence from the driven corridor should remain readable even where sparse
    # depth speckles touched the same cells, but strong occupied evidence wins.
    data = unknown
    data[free_mask] = (242, 246, 248)
    data[occupied_mask] = (188, 48, 48)
    return Image.fromarray(np.flipud(data), mode="RGB"), (width, height)


def _mark_trajectory_corridor(
    free_counts: np.ndarray,
    trajectory: list[Pose2D],
    to_cell,
    resolution_m: float,
    radius_m: float,
) -> None:
    radius_cells = max(1, int(math.ceil(radius_m / resolution_m)))
    height, width = free_counts.shape
    for pose in trajectory:
        center_row, center_col = to_cell(Point2D(pose.x_m, pose.y_m))
        for d_row in range(-radius_cells, radius_cells + 1):
            for d_col in range(-radius_cells, radius_cells + 1):
                if math.hypot(d_row, d_col) * resolution_m > radius_m:
                    continue
                row = center_row + d_row
                col = center_col + d_col
                if 0 <= row < height and 0 <= col < width:
                    free_counts[row, col] = max(int(free_counts[row, col]), 3)


def _bresenham_cells(start: tuple[int, int], end: tuple[int, int]) -> list[tuple[int, int]]:
    row0, col0 = start
    row1, col1 = end
    d_col = abs(col1 - col0)
    d_row = -abs(row1 - row0)
    step_col = 1 if col0 < col1 else -1
    step_row = 1 if row0 < row1 else -1
    err = d_col + d_row
    row, col = row0, col0
    cells: list[tuple[int, int]] = []
    while True:
        cells.append((row, col))
        if row == row1 and col == col1:
            break
        err2 = 2 * err
        if err2 >= d_row:
            err += d_row
            col += step_col
        if err2 <= d_col:
            err += d_col
            row += step_row
    return cells


def _global_occupied_points(local_grid: OccupancyGrid, robot_pose: Pose2D) -> list[Point2D]:
    c_yaw = math.cos(robot_pose.yaw_rad)
    s_yaw = math.sin(robot_pose.yaw_rad)
    points: list[Point2D] = []
    for row_idx, row in enumerate(local_grid.rows()):
        for col_idx, value in enumerate(row):
            if value < OCCUPIED:
                continue
            local = local_grid.cell_center(GridCell(row=row_idx, col=col_idx))
            x = robot_pose.x_m + local.x * c_yaw - local.y * s_yaw
            y = robot_pose.y_m + local.x * s_yaw + local.y * c_yaw
            points.append(Point2D(x, y))
    return points


def _advance_pose(pose: Pose2D, target_time_s: float, linear_mps: float, angular_radps: float) -> Pose2D:
    dt = max(0.0, target_time_s - pose.timestamp_s)
    if dt == 0.0:
        return Pose2D(target_time_s, pose.x_m, pose.y_m, pose.yaw_rad)
    if abs(angular_radps) < 1e-6:
        return Pose2D(
            target_time_s,
            pose.x_m + linear_mps * dt * math.cos(pose.yaw_rad),
            pose.y_m + linear_mps * dt * math.sin(pose.yaw_rad),
            pose.yaw_rad,
        )
    new_yaw = pose.yaw_rad + angular_radps * dt
    radius = linear_mps / angular_radps
    return Pose2D(
        target_time_s,
        pose.x_m + radius * (math.sin(new_yaw) - math.sin(pose.yaw_rad)),
        pose.y_m - radius * (math.cos(new_yaw) - math.cos(pose.yaw_rad)),
        new_yaw,
    )


def _trajectory_length(poses: list[Pose2D]) -> float:
    return sum(math.hypot(b.x_m - a.x_m, b.y_m - a.y_m) for a, b in zip(poses, poses[1:]))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build an initial whole-floor occupancy map from an OAK-D teleop survey.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--max-frames", type=int, default=500)
    parser.add_argument("--frame-stride", type=int, default=6)
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--pose-json", type=Path)
    args = parser.parse_args(argv)

    output = args.output or (args.dataset_dir / "floor_map")
    pose_samples = load_pose_track(args.pose_json) if args.pose_json is not None else None
    report = build_floor_map(
        args.dataset_dir,
        output,
        max_frames=args.max_frames,
        frame_stride=args.frame_stride,
        map_resolution_m=args.resolution,
        pose_samples=pose_samples,
    )
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0 if report.occupied_points > 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
