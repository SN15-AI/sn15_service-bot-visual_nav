from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import numpy as np
from PIL import Image

from sn15_mapping.survey_mapper import Pose2D


@dataclass(frozen=True)
class RecordedScan:
    timestamp_s: float
    frame_id: str
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: tuple[float, ...]


@dataclass(frozen=True)
class RunMapUpdateConfig:
    resolution_m: float = 0.05
    margin_m: float = 1.0
    scan_stride: int = 1
    max_range_m: float = 2.5
    occupied_threshold: int = 2
    free_threshold: int = 1
    anchor_start_x_m: float | None = None
    anchor_start_y_m: float | None = None
    anchor_start_yaw_rad: float | None = None

    def validate(self) -> None:
        if self.resolution_m <= 0.0:
            raise ValueError("resolution_m must be positive")
        if self.margin_m < 0.0:
            raise ValueError("margin_m must be non-negative")
        if self.scan_stride <= 0:
            raise ValueError("scan_stride must be positive")
        if self.max_range_m <= 0.0:
            raise ValueError("max_range_m must be positive")
        if self.occupied_threshold <= 0 or self.free_threshold <= 0:
            raise ValueError("thresholds must be positive")
        anchors = (self.anchor_start_x_m, self.anchor_start_y_m, self.anchor_start_yaw_rad)
        if any(value is None for value in anchors) and any(value is not None for value in anchors):
            raise ValueError("anchor_start_x_m, anchor_start_y_m, and anchor_start_yaw_rad must be set together")


@dataclass(frozen=True)
class RunMapUpdateReport:
    run_dir: str
    output_dir: str
    odometry_samples: int
    scans: int
    skipped_scans: int
    used_scans: int
    occupied_cells: int
    free_cells: int
    width_px: int
    height_px: int
    resolution_m: float
    pose_frame_id: str
    trajectory_length_m: float
    net_displacement_m: float
    trajectory_bbox_width_m: float
    trajectory_bbox_height_m: float
    max_pose_jump_m: float
    evidence_density: float
    command_samples: int
    nonzero_command_samples: int
    real_drive_command_samples: int
    imu_samples: int
    active_imu_samples: int
    coverage_state_samples: int
    coverage_forward_state_samples: int
    coverage_turn_state_samples: int
    coverage_terminal_mode: str
    coverage_terminal_reason: str
    coverage_terminal_fault: str
    map_image: str
    evidence_json: str


def update_map_from_run_events(
    run_dir: Path,
    output_dir: Path,
    config: RunMapUpdateConfig | None = None,
) -> RunMapUpdateReport:
    config = config or RunMapUpdateConfig()
    config.validate()
    events_path = run_dir / "events.jsonl"
    if not events_path.exists():
        raise ValueError(f"run events file not found: {events_path}")

    (
        poses,
        scans,
        pose_frame_ids,
        command_samples,
        nonzero_command_samples,
        real_drive_command_samples,
        imu_samples,
        active_imu_samples,
        coverage_state_samples,
        coverage_forward_state_samples,
        coverage_turn_state_samples,
        coverage_terminal_mode,
        coverage_terminal_reason,
        coverage_terminal_fault,
    ) = _load_run_mapping_data(events_path)
    if len(poses) < 2:
        raise ValueError("run has fewer than two odometry samples")
    if not scans:
        raise ValueError("run has no recorded obstacle scans")

    poses = _anchor_poses_to_start(poses, config)
    scans = scans[:: config.scan_stride]
    bounds = _map_bounds(poses, scans, config)
    width = max(32, int(math.ceil((bounds[1] - bounds[0]) / config.resolution_m)))
    height = max(32, int(math.ceil((bounds[3] - bounds[2]) / config.resolution_m)))
    free_counts = np.zeros((height, width), dtype=np.uint16)
    hit_counts = np.zeros((height, width), dtype=np.uint16)

    def to_cell(x_m: float, y_m: float) -> tuple[int, int]:
        col = int((x_m - bounds[0]) / config.resolution_m)
        row = int((y_m - bounds[2]) / config.resolution_m)
        return row, col

    used_scans = 0
    skipped_scans = 0
    for scan in scans:
        if scan.frame_id and scan.frame_id != "base_link":
            skipped_scans += 1
            continue
        pose = _interpolate_pose(poses, scan.timestamp_s)
        if pose is None:
            skipped_scans += 1
            continue
        used_scans += 1
        origin = to_cell(pose.x_m, pose.y_m)
        for index, range_m in enumerate(scan.ranges):
            if not math.isfinite(range_m):
                clear_range_m = min(scan.range_max, config.max_range_m)
                hit = False
            elif range_m < scan.range_min or range_m > min(scan.range_max, config.max_range_m):
                continue
            else:
                clear_range_m = range_m
                hit = True
            angle = pose.yaw_rad + scan.angle_min + index * scan.angle_increment
            end_x = pose.x_m + clear_range_m * math.cos(angle)
            end_y = pose.y_m + clear_range_m * math.sin(angle)
            end = to_cell(end_x, end_y)
            cells = _bresenham_cells(origin, end)
            free_cells = cells[:-1] if hit else cells
            for row, col in free_cells:
                if 0 <= row < height and 0 <= col < width:
                    free_counts[row, col] = min(65535, int(free_counts[row, col]) + 1)
            if hit:
                row, col = end
                if 0 <= row < height and 0 <= col < width:
                    hit_counts[row, col] = min(65535, int(hit_counts[row, col]) + 1)

    output_dir.mkdir(parents=True, exist_ok=True)
    image = _render_evidence_map(free_counts, hit_counts, config)
    map_image = output_dir / "run_map_update.png"
    evidence_json = output_dir / "run_map_update_report.json"
    image.save(map_image)
    report = RunMapUpdateReport(
        run_dir=str(run_dir),
        output_dir=str(output_dir),
        odometry_samples=len(poses),
        scans=len(scans),
        skipped_scans=skipped_scans,
        used_scans=used_scans,
        occupied_cells=int(np.count_nonzero(hit_counts >= config.occupied_threshold)),
        free_cells=int(np.count_nonzero((free_counts >= config.free_threshold) & (hit_counts < config.occupied_threshold))),
        width_px=width,
        height_px=height,
        resolution_m=config.resolution_m,
        pose_frame_id=_single_frame_id(pose_frame_ids),
        trajectory_length_m=_trajectory_length(poses),
        net_displacement_m=_net_displacement(poses),
        trajectory_bbox_width_m=_trajectory_bbox(poses)[0],
        trajectory_bbox_height_m=_trajectory_bbox(poses)[1],
        max_pose_jump_m=_max_pose_jump(poses),
        command_samples=command_samples,
        nonzero_command_samples=nonzero_command_samples,
        real_drive_command_samples=real_drive_command_samples,
        imu_samples=imu_samples,
        active_imu_samples=active_imu_samples,
        coverage_state_samples=coverage_state_samples,
        coverage_forward_state_samples=coverage_forward_state_samples,
        coverage_turn_state_samples=coverage_turn_state_samples,
        coverage_terminal_mode=coverage_terminal_mode,
        coverage_terminal_reason=coverage_terminal_reason,
        coverage_terminal_fault=coverage_terminal_fault,
        evidence_density=float(
            (
                np.count_nonzero(hit_counts >= config.occupied_threshold)
                + np.count_nonzero((free_counts >= config.free_threshold) & (hit_counts < config.occupied_threshold))
            )
            / max(width * height, 1)
        ),
        map_image=str(map_image),
        evidence_json=str(evidence_json),
    )
    evidence_json.write_text(
        json.dumps(
            {
                **asdict(report),
                "bounds": {
                    "min_x_m": bounds[0],
                    "max_x_m": bounds[1],
                    "min_y_m": bounds[2],
                    "max_y_m": bounds[3],
                },
                "config": asdict(config),
            },
            indent=2,
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    return report


def load_run_mapping_events(events_path: Path) -> tuple[list[Pose2D], list[RecordedScan]]:
    (
        poses,
        scans,
        _pose_frame_ids,
        _command_samples,
        _nonzero_command_samples,
        _real_drive_command_samples,
        _imu_samples,
        _active_imu_samples,
        _coverage_state_samples,
        _coverage_forward_state_samples,
        _coverage_turn_state_samples,
        _coverage_terminal_mode,
        _coverage_terminal_reason,
        _coverage_terminal_fault,
    ) = _load_run_mapping_data(events_path)
    return poses, scans


def _load_run_mapping_data(events_path: Path) -> tuple[list[Pose2D], list[RecordedScan], set[str], int, int, int, int, int, int, int, int, str, str, str]:
    poses: list[Pose2D] = []
    scans: list[RecordedScan] = []
    pose_frame_ids: set[str] = set()
    command_samples = 0
    nonzero_command_samples = 0
    real_drive_command_samples = 0
    imu_samples = 0
    active_imu_samples = 0
    previous_accel: tuple[float, float, float] | None = None
    coverage_state_samples = 0
    coverage_forward_state_samples = 0
    coverage_turn_state_samples = 0
    coverage_terminal_mode = ""
    coverage_terminal_reason = ""
    coverage_terminal_fault = ""
    for line in events_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        event = json.loads(line)
        payload = event.get("payload", {})
        timestamp_s = float(event["wall_time_s"])
        if event.get("event") == "vslam_odometry":
            position = payload["position"]
            orientation = payload["orientation"]
            pose_frame_ids.add(str(payload.get("frame_id") or ""))
            poses.append(
                Pose2D(
                    timestamp_s=timestamp_s,
                    x_m=float(position["x"]),
                    y_m=float(position["y"]),
                    yaw_rad=_yaw_from_quaternion(
                        float(orientation.get("x", 0.0)),
                        float(orientation.get("y", 0.0)),
                        float(orientation.get("z", 0.0)),
                        float(orientation.get("w", 1.0)),
                    ),
                )
            )
        elif event.get("event") == "obstacle_scan":
            scans.append(
                RecordedScan(
                    timestamp_s=timestamp_s,
                    frame_id=str(payload.get("frame_id", "")),
                    angle_min=float(payload["angle_min"]),
                    angle_increment=float(payload["angle_increment"]),
                    range_min=float(payload["range_min"]),
                    range_max=float(payload["range_max"]),
                    ranges=tuple(float(value) for value in payload["ranges"]),
                )
            )
        elif event.get("event") == "cmd_vel":
            command_samples += 1
            linear = float(payload.get("linear", {}).get("x", 0.0))
            angular = float(payload.get("angular", {}).get("z", 0.0))
            if abs(linear) > 1e-4 or abs(angular) > 1e-4:
                nonzero_command_samples += 1
        elif event.get("event") == "imu":
            imu_samples += 1
            angular = payload.get("angular_velocity", {}) if isinstance(payload, dict) else {}
            accel = payload.get("linear_acceleration", {}) if isinstance(payload, dict) else {}
            accel_vector = (
                float(accel.get("x", 0.0)),
                float(accel.get("y", 0.0)),
                float(accel.get("z", 0.0)),
            )
            gyro_norm = math.sqrt(
                float(angular.get("x", 0.0)) ** 2
                + float(angular.get("y", 0.0)) ** 2
                + float(angular.get("z", 0.0)) ** 2
            )
            accel_delta = (
                math.sqrt(sum((accel_vector[index] - previous_accel[index]) ** 2 for index in range(3)))
                if previous_accel is not None
                else 0.0
            )
            previous_accel = accel_vector
            if gyro_norm >= 0.08 or accel_delta >= 0.25:
                active_imu_samples += 1
        elif event.get("event") == "drive_bridge_state" and isinstance(payload, dict):
            result = payload.get("result", {})
            if isinstance(result, dict):
                backend = str(result.get("backend") or "")
                linear = float(result.get("linear_mps") or 0.0)
                angular = float(result.get("angular_radps") or 0.0)
                if bool(result.get("accepted")) and backend and backend != "null" and (abs(linear) > 1e-4 or abs(angular) > 1e-4):
                    real_drive_command_samples += 1
        elif event.get("event") == "coverage_sweep_state" and isinstance(payload, dict):
            coverage_state_samples += 1
            reason = str(payload.get("reason") or "")
            if reason == "forward":
                coverage_forward_state_samples += 1
            elif reason in {"begin_turn", "turning", "turn_complete"}:
                coverage_turn_state_samples += 1
            state_payload = payload.get("state", {})
            mode = str(state_payload.get("mode") or "") if isinstance(state_payload, dict) else ""
            fault = str(state_payload.get("fault") or "") if isinstance(state_payload, dict) else ""
            if mode in {"done", "fault"} or reason in {
                "distance_cap",
                "duration_cap",
                "segment_cap",
                "timeout",
                "turn_timeout",
                "turn_no_progress",
                "vslam_turn_not_tracking",
                "blocked",
            }:
                coverage_terminal_mode = mode
                coverage_terminal_reason = reason
                coverage_terminal_fault = fault
    return (
        sorted(poses, key=lambda pose: pose.timestamp_s),
        sorted(scans, key=lambda scan: scan.timestamp_s),
        pose_frame_ids,
        command_samples,
        nonzero_command_samples,
        real_drive_command_samples,
        imu_samples,
        active_imu_samples,
        coverage_state_samples,
        coverage_forward_state_samples,
        coverage_turn_state_samples,
        coverage_terminal_mode,
        coverage_terminal_reason,
        coverage_terminal_fault,
    )


def _single_frame_id(frame_ids: set[str]) -> str:
    non_empty = sorted(frame_id for frame_id in frame_ids if frame_id)
    if len(non_empty) == 1:
        return non_empty[0]
    if not non_empty:
        return ""
    return ",".join(non_empty)


def _trajectory_length(poses: list[Pose2D]) -> float:
    total = 0.0
    for before, after in zip(poses, poses[1:]):
        total += math.hypot(after.x_m - before.x_m, after.y_m - before.y_m)
    return total


def _net_displacement(poses: list[Pose2D]) -> float:
    if len(poses) < 2:
        return 0.0
    return math.hypot(poses[-1].x_m - poses[0].x_m, poses[-1].y_m - poses[0].y_m)


def _trajectory_bbox(poses: list[Pose2D]) -> tuple[float, float]:
    if not poses:
        return 0.0, 0.0
    xs = [pose.x_m for pose in poses]
    ys = [pose.y_m for pose in poses]
    return max(xs) - min(xs), max(ys) - min(ys)


def _max_pose_jump(poses: list[Pose2D]) -> float:
    jump = 0.0
    for before, after in zip(poses, poses[1:]):
        jump = max(jump, math.hypot(after.x_m - before.x_m, after.y_m - before.y_m))
    return jump


def _anchor_poses_to_start(poses: list[Pose2D], config: RunMapUpdateConfig) -> list[Pose2D]:
    if config.anchor_start_x_m is None or config.anchor_start_y_m is None or config.anchor_start_yaw_rad is None:
        return poses
    if not poses:
        return poses
    start = poses[0]
    yaw_delta = _normalize_angle(float(config.anchor_start_yaw_rad) - start.yaw_rad)
    cos_yaw = math.cos(yaw_delta)
    sin_yaw = math.sin(yaw_delta)
    anchored: list[Pose2D] = []
    for pose in poses:
        dx = pose.x_m - start.x_m
        dy = pose.y_m - start.y_m
        anchored.append(
            Pose2D(
                timestamp_s=pose.timestamp_s,
                x_m=float(config.anchor_start_x_m) + dx * cos_yaw - dy * sin_yaw,
                y_m=float(config.anchor_start_y_m) + dx * sin_yaw + dy * cos_yaw,
                yaw_rad=_normalize_angle(pose.yaw_rad + yaw_delta),
            )
        )
    return anchored


def _map_bounds(
    poses: list[Pose2D],
    scans: list[RecordedScan],
    config: RunMapUpdateConfig,
) -> tuple[float, float, float, float]:
    xs = [pose.x_m for pose in poses]
    ys = [pose.y_m for pose in poses]
    for scan in scans[:: max(1, len(scans) // 50)]:
        pose = _interpolate_pose(poses, scan.timestamp_s)
        if pose is None:
            continue
        radius = min(scan.range_max, config.max_range_m)
        xs.extend([pose.x_m - radius, pose.x_m + radius])
        ys.extend([pose.y_m - radius, pose.y_m + radius])
    return min(xs) - config.margin_m, max(xs) + config.margin_m, min(ys) - config.margin_m, max(ys) + config.margin_m


def _interpolate_pose(poses: list[Pose2D], timestamp_s: float) -> Pose2D | None:
    if timestamp_s < poses[0].timestamp_s or timestamp_s > poses[-1].timestamp_s:
        return None
    for before, after in zip(poses, poses[1:]):
        if before.timestamp_s <= timestamp_s <= after.timestamp_s:
            dt = after.timestamp_s - before.timestamp_s
            if dt <= 0.0:
                return before
            ratio = (timestamp_s - before.timestamp_s) / dt
            yaw_delta = _normalize_angle(after.yaw_rad - before.yaw_rad)
            return Pose2D(
                timestamp_s=timestamp_s,
                x_m=before.x_m + ratio * (after.x_m - before.x_m),
                y_m=before.y_m + ratio * (after.y_m - before.y_m),
                yaw_rad=_normalize_angle(before.yaw_rad + ratio * yaw_delta),
            )
    return poses[-1]


def _render_evidence_map(free_counts: np.ndarray, hit_counts: np.ndarray, config: RunMapUpdateConfig) -> Image.Image:
    data = np.full((*free_counts.shape, 3), (172, 181, 188), dtype=np.uint8)
    occupied = hit_counts >= config.occupied_threshold
    free = (free_counts >= config.free_threshold) & ~occupied
    data[free] = (242, 246, 248)
    data[occupied] = (188, 48, 48)
    return Image.fromarray(np.flipud(data), mode="RGB")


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


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Fuse one recorded ROS navigation run into a local occupancy evidence map.")
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--scan-stride", type=int, default=1)
    parser.add_argument("--anchor-start-x-m", type=float)
    parser.add_argument("--anchor-start-y-m", type=float)
    parser.add_argument("--anchor-start-yaw-rad", type=float)
    args = parser.parse_args(argv)

    output = args.output or (args.run_dir / "map_update")
    report = update_map_from_run_events(
        args.run_dir,
        output,
        RunMapUpdateConfig(
            resolution_m=args.resolution,
            scan_stride=args.scan_stride,
            anchor_start_x_m=args.anchor_start_x_m,
            anchor_start_y_m=args.anchor_start_y_m,
            anchor_start_yaw_rad=args.anchor_start_yaw_rad,
        ),
    )
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0


def complete_run_map_update_main(argv: list[str] | None = None) -> int:
    from sn15_mapping.canonical_map import CanonicalUpdateConfig

    argv = list(sys.argv[1:] if argv is None else argv)
    parser = argparse.ArgumentParser(description="Build a run evidence map, validate it, and promote it into the canonical map.")
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--canonical-dir", type=Path, default=Path("data/maps/current"))
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--scan-stride", type=int, default=1)
    parser.add_argument("--min-used-scans", type=int, default=10)
    parser.add_argument("--min-evidence-cells", type=int, default=100)
    parser.add_argument("--min-trajectory-length-m", type=float, default=0.05)
    parser.add_argument("--min-nonzero-command-samples", type=int, default=3)
    parser.add_argument("--min-real-drive-command-samples", type=int, default=3)
    parser.add_argument("--min-imu-samples", type=int, default=10)
    parser.add_argument("--min-active-imu-samples", type=int, default=3)
    parser.add_argument("--max-pose-jump-m", type=float, default=0.50)
    parser.add_argument("--anchor-start-x-m", type=float)
    parser.add_argument("--anchor-start-y-m", type=float)
    parser.add_argument("--anchor-start-yaw-rad", type=float)
    args = parser.parse_args(argv)

    result = complete_run_map_update(
        args.run_dir,
        canonical_dir=args.canonical_dir,
        update_config=RunMapUpdateConfig(
            resolution_m=args.resolution,
            scan_stride=args.scan_stride,
            anchor_start_x_m=args.anchor_start_x_m,
            anchor_start_y_m=args.anchor_start_y_m,
            anchor_start_yaw_rad=args.anchor_start_yaw_rad,
        ),
        promotion_config=CanonicalUpdateConfig(
            min_used_scans=args.min_used_scans,
            min_evidence_cells=args.min_evidence_cells,
            min_trajectory_length_m=args.min_trajectory_length_m,
            min_nonzero_command_samples=args.min_nonzero_command_samples,
            min_real_drive_command_samples=args.min_real_drive_command_samples,
            min_imu_samples=args.min_imu_samples,
            min_active_imu_samples=args.min_active_imu_samples,
            max_pose_jump_m=args.max_pose_jump_m,
        ),
    )
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0


def complete_run_map_update(
    run_dir: Path,
    *,
    canonical_dir: Path,
    update_config: RunMapUpdateConfig | None = None,
    promotion_config: object | None = None,
) -> dict[str, object]:
    from sn15_mapping.canonical_map import CanonicalUpdateConfig, promote_run_map_update_to_canonical

    promotion_config = promotion_config or CanonicalUpdateConfig()
    if not isinstance(promotion_config, CanonicalUpdateConfig):
        raise TypeError("promotion_config must be a CanonicalUpdateConfig")
    update_report = update_map_from_run_events(
        run_dir,
        run_dir / "map_update",
        update_config,
    )
    promotion_report = promote_run_map_update_to_canonical(
        run_dir,
        canonical_dir,
        config=promotion_config,
    )
    return {
        "run_map_update": asdict(update_report),
        "canonical_promotion": asdict(promotion_report),
    }


if __name__ == "__main__":
    raise SystemExit(main())
