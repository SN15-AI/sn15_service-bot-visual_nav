from __future__ import annotations

import numpy as np


def sanitize_xyz_points(
    points: np.ndarray,
    min_depth_m: float,
    max_depth_m: float,
    voxel_leaf_m: float = 0.0,
    min_points_per_voxel: int = 1,
    max_points: int = 0,
) -> np.ndarray:
    if min_depth_m < 0.0:
        raise ValueError("min_depth_m must be non-negative")
    if max_depth_m <= min_depth_m:
        raise ValueError("max_depth_m must be greater than min_depth_m")
    if voxel_leaf_m < 0.0:
        raise ValueError("voxel_leaf_m must be non-negative")
    if min_points_per_voxel <= 0:
        raise ValueError("min_points_per_voxel must be positive")
    if max_points < 0:
        raise ValueError("max_points must be non-negative")
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points must have shape Nx3")

    xyz = points.astype(np.float32, copy=False)
    finite = np.isfinite(xyz).all(axis=1)
    depth = xyz[:, 2]
    in_depth_range = (depth >= min_depth_m) & (depth <= max_depth_m)
    filtered = xyz[finite & in_depth_range]
    if voxel_leaf_m > 0.0 and len(filtered) > 1:
        voxel_ids = np.floor(filtered / np.float32(voxel_leaf_m)).astype(np.int32, copy=False)
        _, unique_indices, counts = np.unique(voxel_ids, axis=0, return_index=True, return_counts=True)
        if min_points_per_voxel > 1:
            unique_indices = unique_indices[counts >= min_points_per_voxel]
        filtered = filtered[np.sort(unique_indices)]
    if max_points > 0 and len(filtered) > max_points:
        indices = np.linspace(0, len(filtered) - 1, num=max_points, dtype=np.int64)
        filtered = filtered[indices]
    return filtered.astype(np.float32, copy=False)
