from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from math import cos, radians, sin, tan
from pathlib import Path

import numpy as np

from sn15_camera.dataset import RecordedDataset, RecordedFrame
from sn15_mapping.calibration import CameraIntrinsics, fallback_intrinsics
from sn15_navigation.geometry import Point2D
from sn15_navigation.occupancy_grid import OCCUPIED, OccupancyGrid


@dataclass(frozen=True)
class DepthProjectionConfig:
    grid_width_m: float = 8.0
    grid_height_m: float = 8.0
    resolution_m: float = 0.05
    min_depth_m: float = 0.35
    max_depth_m: float = 5.0
    camera_height_m: float = 0.85
    camera_pitch_deg: float = -8.0
    min_obstacle_height_m: float = 0.08
    max_obstacle_height_m: float = 1.8
    sample_stride: int = 4
    inflation_radius_m: float = 0.35


@dataclass(frozen=True)
class DepthProjectionResult:
    occupied_cells: int
    valid_depth_pixels: int
    projected_points: int
    rejected_points: int
    nearest_obstacle_m: float | None
    grid_width: int
    grid_height: int


@dataclass(frozen=True)
class DatasetProjectionReport:
    dataset_dir: str
    evaluated_frames: int
    frames_with_obstacles: int
    avg_occupied_cells: float
    avg_projected_points: float
    nearest_obstacle_m: float | None


class DepthToGridProjector:
    def __init__(self, config: DepthProjectionConfig) -> None:
        if config.sample_stride <= 0:
            raise ValueError("sample_stride must be positive")
        self.config = config

    def project(self, depth_mm: np.ndarray, intrinsics: CameraIntrinsics) -> tuple[OccupancyGrid, DepthProjectionResult]:
        grid = self._new_grid()
        valid_depth_pixels = int(np.count_nonzero(depth_mm))
        projected_points = 0
        rejected_points = 0
        nearest: float | None = None
        pitch = radians(self.config.camera_pitch_deg)
        c_pitch = cos(pitch)
        s_pitch = sin(pitch)

        for v in range(0, depth_mm.shape[0], self.config.sample_stride):
            for u in range(0, depth_mm.shape[1], self.config.sample_stride):
                depth_m = float(depth_mm[v, u]) / 1000.0
                if depth_m < self.config.min_depth_m or depth_m > self.config.max_depth_m:
                    continue

                x_cam = (u - intrinsics.cx) * depth_m / intrinsics.fx
                y_cam = (v - intrinsics.cy) * depth_m / intrinsics.fy
                z_cam = depth_m

                # Camera frame convention here is x right, y down, z forward.
                forward = z_cam * c_pitch - y_cam * s_pitch
                vertical = self.config.camera_height_m - (z_cam * s_pitch + y_cam * c_pitch)
                lateral = x_cam

                if (
                    forward <= 0.0
                    or vertical < self.config.min_obstacle_height_m
                    or vertical > self.config.max_obstacle_height_m
                ):
                    rejected_points += 1
                    continue

                cell = grid.world_to_cell(Point2D(forward, lateral))
                if grid.in_bounds(cell):
                    grid.set(cell, OCCUPIED)
                    projected_points += 1
                    nearest = forward if nearest is None else min(nearest, forward)
                else:
                    rejected_points += 1

        inflated = grid.inflated(self.config.inflation_radius_m)
        occupied_cells = sum(1 for row in inflated.rows() for value in row if value >= OCCUPIED)
        result = DepthProjectionResult(
            occupied_cells=occupied_cells,
            valid_depth_pixels=valid_depth_pixels,
            projected_points=projected_points,
            rejected_points=rejected_points,
            nearest_obstacle_m=nearest,
            grid_width=inflated.width,
            grid_height=inflated.height,
        )
        return inflated, result

    def _new_grid(self) -> OccupancyGrid:
        width = int(self.config.grid_height_m / self.config.resolution_m)
        height = int(self.config.grid_width_m / self.config.resolution_m)
        return OccupancyGrid(
            width=width,
            height=height,
            resolution_m=self.config.resolution_m,
            origin_x_m=0.0,
            origin_y_m=-self.config.grid_height_m / 2.0,
        )


def intrinsics_for_depth(dataset: RecordedDataset, depth_frame: RecordedFrame) -> CameraIntrinsics:
    calibration_path = dataset.dataset_dir / "calibration.json"
    if calibration_path.exists():
        calibration = json.loads(calibration_path.read_text(encoding="utf-8"))
        matrix, width, height = _find_stereo_intrinsics(calibration)
        if matrix is not None and width and height:
            scale_x = depth_frame.width / float(width)
            scale_y = depth_frame.height / float(height)
            return CameraIntrinsics(
                fx=float(matrix[0][0]) * scale_x,
                fy=float(matrix[1][1]) * scale_y,
                cx=float(matrix[0][2]) * scale_x,
                cy=float(matrix[1][2]) * scale_y,
            )

    return _fallback_intrinsics(depth_frame)


def project_dataset_first_depth(
    dataset_dir: Path,
    config: DepthProjectionConfig,
) -> DepthProjectionResult:
    dataset = RecordedDataset(dataset_dir)
    depth_frames = dataset.streams.get("depth", [])
    if not depth_frames:
        raise ValueError("dataset has no depth frames")
    frame = depth_frames[0]
    depth = dataset.load_depth_mm(frame)
    intrinsics = intrinsics_for_depth(dataset, frame)
    _, result = DepthToGridProjector(config).project(depth, intrinsics)
    return result


def evaluate_dataset(
    dataset_dir: Path,
    config: DepthProjectionConfig,
    max_frames: int = 20,
    min_depth_valid_ratio: float = 0.05,
) -> DatasetProjectionReport:
    dataset = RecordedDataset(dataset_dir)
    depth_frames = dataset.streams.get("depth", [])
    if not depth_frames:
        raise ValueError("dataset has no depth frames")

    results: list[DepthProjectionResult] = []
    for frame in depth_frames:
        if len(results) >= max_frames:
            break
        depth = dataset.load_depth_mm(frame)
        valid_ratio = float(np.count_nonzero(depth)) / float(depth.size)
        if valid_ratio < min_depth_valid_ratio:
            continue
        intrinsics = intrinsics_for_depth(dataset, frame)
        _, result = DepthToGridProjector(config).project(depth, intrinsics)
        results.append(result)

    if not results:
        return DatasetProjectionReport(
            dataset_dir=str(dataset_dir),
            evaluated_frames=0,
            frames_with_obstacles=0,
            avg_occupied_cells=0.0,
            avg_projected_points=0.0,
            nearest_obstacle_m=None,
        )

    nearest_values = [result.nearest_obstacle_m for result in results if result.nearest_obstacle_m is not None]
    return DatasetProjectionReport(
        dataset_dir=str(dataset_dir),
        evaluated_frames=len(results),
        frames_with_obstacles=sum(1 for result in results if result.projected_points > 0),
        avg_occupied_cells=sum(result.occupied_cells for result in results) / len(results),
        avg_projected_points=sum(result.projected_points for result in results) / len(results),
        nearest_obstacle_m=min(nearest_values) if nearest_values else None,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Project recorded OAK-D depth into a local occupancy grid.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--frame-index", type=int, default=0)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--sample-stride", type=int, default=4)
    parser.add_argument("--min-depth-m", type=float, default=0.35)
    parser.add_argument("--max-depth-m", type=float, default=5.0)
    args = parser.parse_args(argv)

    config = DepthProjectionConfig(
        sample_stride=args.sample_stride,
        min_depth_m=args.min_depth_m,
        max_depth_m=args.max_depth_m,
    )
    if args.max_frames > 0:
        report = evaluate_dataset(args.dataset_dir, config, max_frames=args.max_frames)
        print(json.dumps(asdict(report), indent=2, sort_keys=True))
        return 0 if report.frames_with_obstacles > 0 else 2

    dataset = RecordedDataset(args.dataset_dir)
    depth_frames = dataset.streams.get("depth", [])
    if not depth_frames:
        raise SystemExit("dataset has no depth frames")
    frame = depth_frames[args.frame_index]
    depth = dataset.load_depth_mm(frame)
    intrinsics = intrinsics_for_depth(dataset, frame)
    _, result = DepthToGridProjector(config).project(depth, intrinsics)
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.projected_points > 0 else 2


def _find_stereo_intrinsics(calibration: dict[str, object]) -> tuple[list[list[float]] | None, int | None, int | None]:
    for socket_id, camera_data in calibration.get("cameraData", []):
        if socket_id in (1, 2):
            matrix = camera_data.get("intrinsicMatrix")
            width = camera_data.get("width")
            height = camera_data.get("height")
            return matrix, int(width), int(height)
    return None, None, None


def _fallback_intrinsics(frame: RecordedFrame) -> CameraIntrinsics:
    return fallback_intrinsics(frame.width, frame.height)


if __name__ == "__main__":
    raise SystemExit(main())
