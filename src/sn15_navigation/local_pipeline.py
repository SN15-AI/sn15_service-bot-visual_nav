from __future__ import annotations

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

from sn15_camera.dataset import RecordedDataset
from sn15_mapping.depth_projector import DepthProjectionConfig, DepthToGridProjector, intrinsics_for_depth

from .controller import PurePursuitController, VelocityCommand
from .geometry import Point2D, Pose2D
from .occupancy_grid import GridCell, OccupancyGrid
from .planner import AStarPlanner, PlanningError
from .safety import SafetyEnvelope


@dataclass(frozen=True)
class LocalNavigationConfig:
    goal_forward_m: float = 3.0
    lookahead_m: float = 0.65
    max_linear_mps: float = 0.45
    max_angular_radps: float = 1.0
    goal_tolerance_m: float = 0.15
    hard_stop_distance_m: float = 0.45
    slow_distance_m: float = 1.2


@dataclass(frozen=True)
class LocalNavigationResult:
    ok: bool
    reason: str
    path_points: int
    raw_command: VelocityCommand
    safe_command: VelocityCommand
    nearest_obstacle_m: float | None
    projected_points: int
    occupied_cells: int


@dataclass(frozen=True)
class DatasetNavigationReport:
    dataset_dir: str
    evaluated_frames: int
    ok_frames: int
    stopped_frames: int
    avg_safe_linear_mps: float
    min_nearest_obstacle_m: float | None


class LocalNavigationPipeline:
    def __init__(self, mapping_config: DepthProjectionConfig, navigation_config: LocalNavigationConfig) -> None:
        self.mapping_config = mapping_config
        self.navigation_config = navigation_config
        self.projector = DepthToGridProjector(mapping_config)
        self.planner = AStarPlanner()
        self.controller = PurePursuitController(
            lookahead_m=navigation_config.lookahead_m,
            max_linear_mps=navigation_config.max_linear_mps,
            max_angular_radps=navigation_config.max_angular_radps,
            goal_tolerance_m=navigation_config.goal_tolerance_m,
        )
        self.safety = SafetyEnvelope(
            hard_stop_distance_m=navigation_config.hard_stop_distance_m,
            slow_distance_m=navigation_config.slow_distance_m,
        )

    def run(self, depth_mm, intrinsics) -> LocalNavigationResult:
        grid, projection = self.projector.project(depth_mm, intrinsics)
        start = Point2D(0.25, 0.0)
        goal = _nearest_traversable_goal(grid, Point2D(self.navigation_config.goal_forward_m, 0.0))

        try:
            path = self.planner.plan(grid, start, goal)
        except PlanningError as exc:
            stop = VelocityCommand(0.0, 0.0)
            return LocalNavigationResult(
                ok=False,
                reason=str(exc),
                path_points=0,
                raw_command=stop,
                safe_command=stop,
                nearest_obstacle_m=projection.nearest_obstacle_m,
                projected_points=projection.projected_points,
                occupied_cells=projection.occupied_cells,
            )

        raw_command = self.controller.compute(Pose2D(start.x, start.y, 0.0), path)
        safe_command = self.safety.limit(raw_command, projection.nearest_obstacle_m)
        safety_ok = projection.nearest_obstacle_m is not None and (
            safe_command.linear_mps > 0.0 or raw_command.linear_mps == 0.0
        )
        return LocalNavigationResult(
            ok=safety_ok,
            reason="ok" if safety_ok else "no obstacle distance available",
            path_points=len(path),
            raw_command=raw_command,
            safe_command=safe_command,
            nearest_obstacle_m=projection.nearest_obstacle_m,
            projected_points=projection.projected_points,
            occupied_cells=projection.occupied_cells,
        )


def _nearest_traversable_goal(grid: OccupancyGrid, desired: Point2D, search_radius_cells: int = 12) -> Point2D:
    desired_cell = grid.world_to_cell(desired)
    if grid.is_traversable(desired_cell):
        return grid.cell_center(desired_cell)

    candidates: list[GridCell] = []
    for radius in range(1, search_radius_cells + 1):
        for d_row in range(-radius, radius + 1):
            for d_col in range(-radius, radius + 1):
                if abs(d_row) != radius and abs(d_col) != radius:
                    continue
                candidate = GridCell(desired_cell.row + d_row, desired_cell.col + d_col)
                if grid.is_traversable(candidate):
                    candidates.append(candidate)
        if candidates:
            return grid.cell_center(min(candidates, key=lambda cell: grid.cell_center(cell).distance_to(desired)))
    return desired


def run_dataset_frame(
    dataset_dir: Path,
    frame_index: int,
    mapping_config: DepthProjectionConfig,
    navigation_config: LocalNavigationConfig,
) -> LocalNavigationResult:
    dataset = RecordedDataset(dataset_dir)
    depth_frames = dataset.streams.get("depth", [])
    if not depth_frames:
        raise ValueError("dataset has no depth frames")
    frame = depth_frames[frame_index]
    depth_mm = dataset.load_depth_mm(frame)
    intrinsics = intrinsics_for_depth(dataset, frame)
    return LocalNavigationPipeline(mapping_config, navigation_config).run(depth_mm, intrinsics)


def evaluate_dataset_navigation(
    dataset_dir: Path,
    mapping_config: DepthProjectionConfig,
    navigation_config: LocalNavigationConfig,
    max_frames: int = 20,
    min_depth_valid_ratio: float = 0.05,
) -> DatasetNavigationReport:
    dataset = RecordedDataset(dataset_dir)
    pipeline = LocalNavigationPipeline(mapping_config, navigation_config)
    results: list[LocalNavigationResult] = []
    for frame in dataset.streams.get("depth", []):
        if len(results) >= max_frames:
            break
        depth_mm = dataset.load_depth_mm(frame)
        valid_ratio = float((depth_mm > 0).sum()) / float(depth_mm.size)
        if valid_ratio < min_depth_valid_ratio:
            continue
        intrinsics = intrinsics_for_depth(dataset, frame)
        results.append(pipeline.run(depth_mm, intrinsics))

    if not results:
        return DatasetNavigationReport(
            dataset_dir=str(dataset_dir),
            evaluated_frames=0,
            ok_frames=0,
            stopped_frames=0,
            avg_safe_linear_mps=0.0,
            min_nearest_obstacle_m=None,
        )

    nearest_values = [result.nearest_obstacle_m for result in results if result.nearest_obstacle_m is not None]
    return DatasetNavigationReport(
        dataset_dir=str(dataset_dir),
        evaluated_frames=len(results),
        ok_frames=sum(1 for result in results if result.ok),
        stopped_frames=sum(1 for result in results if result.safe_command.linear_mps == 0.0),
        avg_safe_linear_mps=sum(result.safe_command.linear_mps for result in results) / len(results),
        min_nearest_obstacle_m=min(nearest_values) if nearest_values else None,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run offline local navigation on a recorded depth frame.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--frame-index", type=int, default=0)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--goal-forward-m", type=float, default=3.0)
    parser.add_argument("--sample-stride", type=int, default=4)
    args = parser.parse_args(argv)

    mapping_config = DepthProjectionConfig(sample_stride=args.sample_stride)
    navigation_config = LocalNavigationConfig(goal_forward_m=args.goal_forward_m)
    if args.max_frames > 0:
        report = evaluate_dataset_navigation(
            dataset_dir=args.dataset_dir,
            mapping_config=mapping_config,
            navigation_config=navigation_config,
            max_frames=args.max_frames,
        )
        print(json.dumps(asdict(report), indent=2, sort_keys=True))
        return 0 if report.ok_frames > 0 else 2

    result = run_dataset_frame(
        dataset_dir=args.dataset_dir,
        frame_index=args.frame_index,
        mapping_config=mapping_config,
        navigation_config=navigation_config,
    )
    print(json.dumps(asdict(result), indent=2, sort_keys=True))
    return 0 if result.ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
