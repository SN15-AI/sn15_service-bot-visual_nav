from __future__ import annotations

import json
from dataclasses import dataclass
from math import radians, tan

from sn15_camera.streams import CameraFrame


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


def intrinsics_from_calibration_json(calibration_json: str | None, depth_frame: CameraFrame) -> CameraIntrinsics:
    if calibration_json:
        calibration = json.loads(calibration_json)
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
    return fallback_intrinsics(depth_frame.width, depth_frame.height)


def fallback_intrinsics(width: int, height: int, horizontal_fov_deg: float = 80.0) -> CameraIntrinsics:
    fx = width / (2.0 * tan(radians(horizontal_fov_deg) / 2.0))
    return CameraIntrinsics(fx=fx, fy=fx, cx=width / 2.0, cy=height / 2.0)


def _find_stereo_intrinsics(calibration: dict[str, object]) -> tuple[list[list[float]] | None, int | None, int | None]:
    for socket_id, camera_data in calibration.get("cameraData", []):
        if socket_id in (1, 2):
            matrix = camera_data.get("intrinsicMatrix")
            width = camera_data.get("width")
            height = camera_data.get("height")
            return matrix, int(width), int(height)
    return None, None, None
