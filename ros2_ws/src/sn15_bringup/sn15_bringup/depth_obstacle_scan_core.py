from __future__ import annotations

from dataclasses import dataclass
from math import ceil

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    def validate(self) -> None:
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError("camera focal lengths must be positive")


@dataclass(frozen=True)
class DepthObstacleScanConfig:
    camera_x_m: float = 0.175
    camera_y_m: float = 0.0
    camera_z_m: float = 0.67
    min_obstacle_height_m: float = 0.08
    max_obstacle_height_m: float = 1.20
    range_min_m: float = 0.12
    range_max_m: float = 2.50
    angle_min_rad: float = -0.95
    angle_max_rad: float = 0.95
    angle_increment_rad: float = 0.01
    row_stride: int = 3
    col_stride: int = 2
    row_min_ratio: float = 0.0
    row_max_ratio: float = 1.0
    min_points_per_bin: int = 2
    self_mask_front_m: float = 0.36
    self_mask_rear_m: float = 0.34
    self_mask_half_width_m: float = 0.24

    def validate(self) -> None:
        if self.min_obstacle_height_m < 0.0:
            raise ValueError("min_obstacle_height_m must be non-negative")
        if self.max_obstacle_height_m <= self.min_obstacle_height_m:
            raise ValueError("max_obstacle_height_m must be greater than min_obstacle_height_m")
        if self.range_min_m <= 0.0 or self.range_max_m <= self.range_min_m:
            raise ValueError("range bounds must be positive and increasing")
        if self.angle_max_rad <= self.angle_min_rad:
            raise ValueError("angle_max_rad must be greater than angle_min_rad")
        if self.angle_increment_rad <= 0.0:
            raise ValueError("angle_increment_rad must be positive")
        if self.row_stride <= 0 or self.col_stride <= 0:
            raise ValueError("row_stride and col_stride must be positive")
        if not (0.0 <= self.row_min_ratio < self.row_max_ratio <= 1.0):
            raise ValueError("row ROI ratios must satisfy 0.0 <= min < max <= 1.0")
        if self.min_points_per_bin <= 0:
            raise ValueError("min_points_per_bin must be positive")
        if self.self_mask_front_m < 0.0 or self.self_mask_rear_m < 0.0 or self.self_mask_half_width_m < 0.0:
            raise ValueError("self mask dimensions must be non-negative")


@dataclass(frozen=True)
class ObstacleScanResult:
    ranges: tuple[float, ...]
    sampled_points: int
    valid_depth_points: int
    projected_points: int
    obstacle_points: int
    floor_rejected_points: int
    self_rejected_points: int


def depth_to_obstacle_scan(
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
    config: DepthObstacleScanConfig,
) -> ObstacleScanResult:
    intrinsics.validate()
    config.validate()
    if depth_m.ndim != 2:
        raise ValueError("depth_m must be a 2D array")

    height, width = depth_m.shape
    row_start = int(np.floor(np.float32(height) * np.float32(config.row_min_ratio)))
    row_end = int(np.ceil(np.float32(height) * np.float32(config.row_max_ratio)))
    row_start = max(0, min(row_start, height))
    row_end = max(row_start + 1, min(row_end, height))

    rows = np.arange(row_start, row_end, config.row_stride, dtype=np.float32)
    cols = np.arange(0, width, config.col_stride, dtype=np.float32)
    if rows.size == 0 or cols.size == 0:
        return _empty_scan(config, 0, 0, 0, 0, 0, 0)

    uu, vv = np.meshgrid(cols, rows)
    sampled = depth_m[row_start:row_end: config.row_stride, :: config.col_stride].astype(np.float32, copy=False)
    sampled_points = int(sampled.size)
    finite = np.isfinite(sampled) & (sampled > 0.0)
    valid_depth_points = int(np.count_nonzero(finite))
    if not np.any(finite):
        return _empty_scan(config, sampled_points, 0, 0, 0, 0, 0)

    z_opt = sampled[finite]
    x_opt = (uu[finite] - np.float32(intrinsics.cx)) * z_opt / np.float32(intrinsics.fx)
    y_opt = (vv[finite] - np.float32(intrinsics.cy)) * z_opt / np.float32(intrinsics.fy)

    # ROS optical frame convention is x right, y down, z forward. With the OAK
    # mounted level, base_link is x forward, y left, z up.
    base_x = np.float32(config.camera_x_m) + z_opt
    base_y = np.float32(config.camera_y_m) - x_opt
    base_z = np.float32(config.camera_z_m) - y_opt
    planar_range = np.hypot(base_x, base_y)
    angle = np.arctan2(base_y, base_x)

    height_ok = (base_z >= np.float32(config.min_obstacle_height_m)) & (
        base_z <= np.float32(config.max_obstacle_height_m)
    )
    range_ok = (planar_range >= np.float32(config.range_min_m)) & (planar_range <= np.float32(config.range_max_m))
    angle_ok = (angle >= np.float32(config.angle_min_rad)) & (angle <= np.float32(config.angle_max_rad))
    self_mask = (
        (base_x >= np.float32(-config.self_mask_rear_m))
        & (base_x <= np.float32(config.self_mask_front_m))
        & (np.abs(base_y) <= np.float32(config.self_mask_half_width_m))
    )
    keep = height_ok & range_ok & angle_ok & ~self_mask

    floor_rejected = int(np.count_nonzero(~height_ok))
    self_rejected = int(np.count_nonzero(self_mask & height_ok))
    bin_count = _bin_count(config)
    ranges = np.full(bin_count, np.inf, dtype=np.float32)
    if np.any(keep):
        indices = np.floor((angle[keep] - np.float32(config.angle_min_rad)) / np.float32(config.angle_increment_rad)).astype(
            np.int32,
            copy=False,
        )
        indices = np.clip(indices, 0, bin_count - 1)
        np.minimum.at(ranges, indices, planar_range[keep].astype(np.float32, copy=False))
        if config.min_points_per_bin > 1:
            counts = np.bincount(indices, minlength=bin_count)
            ranges[counts < config.min_points_per_bin] = np.inf

    return ObstacleScanResult(
        ranges=tuple(float(value) for value in ranges),
        sampled_points=sampled_points,
        valid_depth_points=valid_depth_points,
        projected_points=valid_depth_points,
        obstacle_points=int(np.count_nonzero(keep)),
        floor_rejected_points=floor_rejected,
        self_rejected_points=self_rejected,
    )


def _bin_count(config: DepthObstacleScanConfig) -> int:
    return int(ceil((config.angle_max_rad - config.angle_min_rad) / config.angle_increment_rad)) + 1


def _empty_scan(
    config: DepthObstacleScanConfig,
    sampled_points: int,
    valid_depth_points: int,
    projected_points: int,
    obstacle_points: int,
    floor_rejected_points: int,
    self_rejected_points: int,
) -> ObstacleScanResult:
    return ObstacleScanResult(
        ranges=tuple(float("inf") for _ in range(_bin_count(config))),
        sampled_points=sampled_points,
        valid_depth_points=valid_depth_points,
        projected_points=projected_points,
        obstacle_points=obstacle_points,
        floor_rejected_points=floor_rejected_points,
        self_rejected_points=self_rejected_points,
    )


def blocked_stop_scan_ranges(config: DepthObstacleScanConfig) -> tuple[float, ...]:
    config.validate()
    return tuple(config.range_min_m for _ in range(_bin_count(config)))
