from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

from PIL import Image


@dataclass(frozen=True)
class MapAlignment:
    rotation_deg: float = 0.0
    scale: float = 1.0
    origin_x_m: float = 0.0
    origin_y_m: float = 0.0
    yaw_offset_deg: float = 0.0


@dataclass(frozen=True)
class CanonicalMapReport:
    source_survey: str
    source_image: str
    output_dir: str
    map_image: str
    map_metadata: str
    width_px: int
    height_px: int
    resolution_m: float
    alignment: MapAlignment


@dataclass(frozen=True)
class CanonicalUpdateConfig:
    min_used_scans: int = 10
    min_evidence_cells: int = 100
    min_trajectory_length_m: float = 0.05
    min_nonzero_command_samples: int = 3
    min_real_drive_command_samples: int = 3
    min_imu_samples: int = 10
    min_active_imu_samples: int = 3
    max_pose_jump_m: float = 0.50
    min_net_displacement_to_path_ratio: float = 0.08
    min_trajectory_bbox_span_m: float = 0.50
    max_turn_to_forward_state_ratio: float = 3.0
    occupied_overrides_free: bool = True
    free_only_fills_unknown: bool = True

    def validate(self) -> None:
        if self.min_used_scans < 0:
            raise ValueError("min_used_scans must be non-negative")
        if self.min_evidence_cells < 0:
            raise ValueError("min_evidence_cells must be non-negative")
        if self.min_trajectory_length_m < 0.0:
            raise ValueError("min_trajectory_length_m must be non-negative")
        if self.min_nonzero_command_samples < 0:
            raise ValueError("min_nonzero_command_samples must be non-negative")
        if self.min_real_drive_command_samples < 0:
            raise ValueError("min_real_drive_command_samples must be non-negative")
        if self.min_imu_samples < 0:
            raise ValueError("min_imu_samples must be non-negative")
        if self.min_active_imu_samples < 0:
            raise ValueError("min_active_imu_samples must be non-negative")
        if self.max_pose_jump_m <= 0.0:
            raise ValueError("max_pose_jump_m must be positive")
        if self.min_net_displacement_to_path_ratio < 0.0:
            raise ValueError("min_net_displacement_to_path_ratio must be non-negative")
        if self.min_trajectory_bbox_span_m < 0.0:
            raise ValueError("min_trajectory_bbox_span_m must be non-negative")
        if self.max_turn_to_forward_state_ratio <= 0.0:
            raise ValueError("max_turn_to_forward_state_ratio must be positive")


@dataclass(frozen=True)
class CanonicalUpdateReport:
    promoted: bool
    run_dir: str
    canonical_dir: str
    previous_version_dir: str | None
    updated_free_cells: int
    updated_occupied_cells: int
    skipped_free_over_occupied: int
    width_px: int
    height_px: int
    resolution_m: float
    validation: dict[str, object]


@dataclass(frozen=True)
class CanonicalBootstrapReport:
    bootstrapped: bool
    run_dir: str
    canonical_dir: str
    previous_version_dir: str | None
    width_px: int
    height_px: int
    resolution_m: float
    frame_id: str
    validation: dict[str, object]


def export_canonical_map(
    survey_dir: Path,
    output_dir: Path,
    alignment: MapAlignment | None = None,
) -> CanonicalMapReport:
    alignment = alignment or MapAlignment()
    if alignment.scale <= 0.0:
        raise ValueError("scale must be positive")
    source_image = survey_dir / "floor_map" / "floor_map.png"
    source_report = survey_dir / "floor_map" / "floor_map_report.json"
    if not source_image.exists():
        raise ValueError(f"floor map image not found: {source_image}")
    if not source_report.exists():
        raise ValueError(f"floor map report not found: {source_report}")

    report = json.loads(source_report.read_text(encoding="utf-8"))
    source_resolution = float(report.get("resolution_m", 0.05))
    resolution_m = source_resolution / alignment.scale

    output_dir.mkdir(parents=True, exist_ok=True)
    image = Image.open(source_image).convert("RGB")
    if alignment.scale != 1.0:
        new_size = (
            max(1, int(round(image.width * alignment.scale))),
            max(1, int(round(image.height * alignment.scale))),
        )
        image = image.resize(new_size, Image.Resampling.NEAREST)
    if alignment.rotation_deg:
        image = image.rotate(alignment.rotation_deg, expand=True, fillcolor=(236, 239, 241))

    map_image = output_dir / "map.png"
    metadata_path = output_dir / "map.json"
    source_report_path = output_dir / "source_report.json"
    image.save(map_image)

    metadata = {
        "format": "sn15_canonical_occupancy_map_v1",
        "source_survey": survey_dir.name,
        "source_dir": str(survey_dir),
        "frame_id": "odom",
        "image": map_image.name,
        "width_px": image.width,
        "height_px": image.height,
        "resolution_m": resolution_m,
        "origin_x_m": alignment.origin_x_m,
        "origin_y_m": alignment.origin_y_m,
        "yaw_offset_deg": alignment.yaw_offset_deg,
        "alignment": asdict(alignment),
        "notes": [
            "White pixels are observed traversable/free space.",
            "Red pixels are occupied obstacle evidence from OAK-D depth projection.",
            "Gray pixels are unknown/unobserved space and are not traversable for planning.",
            "Debug trajectory overlays are intentionally excluded from the canonical navigation map.",
            "Manual surveys without a pose source are not metrically complete until visual-inertial pose estimation is added.",
        ],
    }
    metadata_path.write_text(json.dumps(metadata, indent=2, sort_keys=True), encoding="utf-8")
    source_report_path.write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")

    return CanonicalMapReport(
        source_survey=survey_dir.name,
        source_image=str(source_image),
        output_dir=str(output_dir),
        map_image=str(map_image),
        map_metadata=str(metadata_path),
        width_px=image.width,
        height_px=image.height,
        resolution_m=resolution_m,
        alignment=alignment,
    )


def promote_run_map_update_to_canonical(
    run_dir: Path,
    canonical_dir: Path,
    *,
    versions_dir: Path | None = None,
    config: CanonicalUpdateConfig | None = None,
) -> CanonicalUpdateReport:
    config = config or CanonicalUpdateConfig()
    config.validate()
    map_path = canonical_dir / "map.png"
    metadata_path = canonical_dir / "map.json"
    if not map_path.exists() or not metadata_path.exists():
        raise ValueError(f"canonical map is not initialized: {canonical_dir}")

    update_image_path = run_dir / "map_update" / "run_map_update.png"
    update_report_path = run_dir / "map_update" / "run_map_update_report.json"
    if not update_image_path.exists() or not update_report_path.exists():
        raise ValueError(f"run map update is missing for {run_dir}")

    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    update_report = json.loads(update_report_path.read_text(encoding="utf-8"))
    bounds = update_report.get("bounds") or {}
    validation = _validate_run_update(update_report, metadata, config)
    if not validation["accepted"]:
        return CanonicalUpdateReport(
            promoted=False,
            run_dir=str(run_dir),
            canonical_dir=str(canonical_dir),
            previous_version_dir=None,
            updated_free_cells=0,
            updated_occupied_cells=0,
            skipped_free_over_occupied=0,
            width_px=int(metadata["width_px"]),
            height_px=int(metadata["height_px"]),
            resolution_m=float(metadata["resolution_m"]),
            validation=validation,
        )

    resolution_m = float(metadata["resolution_m"])
    current = Image.open(map_path).convert("RGB")
    update = Image.open(update_image_path).convert("RGB")
    update_resolution_m = float(update_report["resolution_m"])
    if abs(update_resolution_m - resolution_m) > 1e-6:
        raise ValueError(f"run update resolution {update_resolution_m} does not match canonical resolution {resolution_m}")

    origin_x = float(metadata.get("origin_x_m", 0.0))
    origin_y = float(metadata.get("origin_y_m", 0.0))
    min_x = float(bounds["min_x_m"])
    min_y = float(bounds["min_y_m"])
    max_x = max(origin_x + current.width * resolution_m, float(bounds["max_x_m"]))
    max_y = max(origin_y + current.height * resolution_m, float(bounds["max_y_m"]))
    new_origin_x = min(origin_x, min_x)
    new_origin_y = min(origin_y, min_y)
    new_width = max(current.width, int(round((max_x - new_origin_x) / resolution_m)))
    new_height = max(current.height, int(round((max_y - new_origin_y) / resolution_m)))

    merged = Image.new("RGB", (new_width, new_height), (172, 181, 188))
    old_offset_x = int(round((origin_x - new_origin_x) / resolution_m))
    old_offset_y_rows = int(round((origin_y - new_origin_y) / resolution_m))
    merged.paste(current, (old_offset_x, new_height - old_offset_y_rows - current.height))

    pixels = merged.load()
    update_pixels = update.load()
    updated_free = 0
    updated_occupied = 0
    skipped_free_over_occupied = 0
    for pixel_y in range(update.height):
        for pixel_x in range(update.width):
            color = update_pixels[pixel_x, pixel_y]
            if _is_free_pixel(color):
                kind = "free"
            elif _is_occupied_pixel(color):
                kind = "occupied"
            else:
                continue
            world_x = min_x + (pixel_x + 0.5) * update_resolution_m
            world_y = min_y + (update.height - pixel_y - 0.5) * update_resolution_m
            col = int((world_x - new_origin_x) / resolution_m)
            row = int((world_y - new_origin_y) / resolution_m)
            target_y = new_height - 1 - row
            if not (0 <= col < new_width and 0 <= target_y < new_height):
                continue
            current_color = pixels[col, target_y]
            if kind == "occupied":
                if config.occupied_overrides_free or not _is_free_pixel(current_color):
                    if current_color != (188, 48, 48):
                        updated_occupied += 1
                    pixels[col, target_y] = (188, 48, 48)
            elif _is_unknown_pixel(current_color) or not config.free_only_fills_unknown:
                if current_color != (242, 246, 248):
                    updated_free += 1
                pixels[col, target_y] = (242, 246, 248)
            elif _is_occupied_pixel(current_color):
                skipped_free_over_occupied += 1

    previous_version_dir = _archive_current_canonical(canonical_dir, versions_dir)
    canonical_dir.mkdir(parents=True, exist_ok=True)
    merged.save(map_path)
    metadata = {
        **metadata,
        "width_px": new_width,
        "height_px": new_height,
        "origin_x_m": new_origin_x,
        "origin_y_m": new_origin_y,
        "last_update_run": run_dir.name,
        "last_update_time_s": time.time(),
        "continuous_update_policy": asdict(config),
    }
    metadata_path.write_text(json.dumps(metadata, indent=2, sort_keys=True), encoding="utf-8")
    report = CanonicalUpdateReport(
        promoted=True,
        run_dir=str(run_dir),
        canonical_dir=str(canonical_dir),
        previous_version_dir=str(previous_version_dir) if previous_version_dir else None,
        updated_free_cells=updated_free,
        updated_occupied_cells=updated_occupied,
        skipped_free_over_occupied=skipped_free_over_occupied,
        width_px=new_width,
        height_px=new_height,
        resolution_m=resolution_m,
        validation=validation,
    )
    (canonical_dir / "last_update_report.json").write_text(json.dumps(asdict(report), indent=2, sort_keys=True), encoding="utf-8")
    with (canonical_dir / "map_history.jsonl").open("a", encoding="utf-8") as file:
        file.write(json.dumps(asdict(report), sort_keys=True) + "\n")
    return report


def bootstrap_canonical_from_run_map_update(
    run_dir: Path,
    canonical_dir: Path,
    *,
    versions_dir: Path | None = None,
    config: CanonicalUpdateConfig | None = None,
) -> CanonicalBootstrapReport:
    config = config or CanonicalUpdateConfig()
    config.validate()
    update_image_path = run_dir / "map_update" / "run_map_update.png"
    update_report_path = run_dir / "map_update" / "run_map_update_report.json"
    if not update_image_path.exists() or not update_report_path.exists():
        raise ValueError(f"run map update is missing for {run_dir}")
    update_report = json.loads(update_report_path.read_text(encoding="utf-8"))
    validation = _validate_run_update_for_bootstrap(update_report, config)
    if not validation["accepted"]:
        existing = _read_existing_dimensions(canonical_dir)
        return CanonicalBootstrapReport(
            bootstrapped=False,
            run_dir=str(run_dir),
            canonical_dir=str(canonical_dir),
            previous_version_dir=None,
            width_px=existing[0],
            height_px=existing[1],
            resolution_m=float(update_report.get("resolution_m") or 0.0),
            frame_id=str(update_report.get("pose_frame_id") or ""),
            validation=validation,
        )

    previous_version_dir = _archive_current_canonical(canonical_dir, versions_dir)
    canonical_dir.mkdir(parents=True, exist_ok=True)
    image = Image.open(update_image_path).convert("RGB")
    image.save(canonical_dir / "map.png")
    bounds = update_report["bounds"]
    metadata = {
        "format": "sn15_canonical_occupancy_map_v1",
        "source_survey": run_dir.name,
        "source_dir": str(run_dir),
        "source_type": "ros_run_map_update",
        "frame_id": str(update_report["pose_frame_id"]),
        "image": "map.png",
        "width_px": image.width,
        "height_px": image.height,
        "resolution_m": float(update_report["resolution_m"]),
        "origin_x_m": float(bounds["min_x_m"]),
        "origin_y_m": float(bounds["min_y_m"]),
        "yaw_offset_deg": 0.0,
        "last_update_run": run_dir.name,
        "last_update_time_s": time.time(),
        "continuous_update_policy": asdict(config),
        "notes": [
            "Bootstrapped from ROS run evidence in the declared frame_id.",
            "White pixels are observed traversable/free space.",
            "Red pixels are occupied obstacle evidence from height-filtered OAK-D depth.",
            "Gray pixels are unknown/unobserved space and are not traversable for planning.",
        ],
    }
    (canonical_dir / "map.json").write_text(json.dumps(metadata, indent=2, sort_keys=True), encoding="utf-8")
    (canonical_dir / "source_report.json").write_text(json.dumps(update_report, indent=2, sort_keys=True), encoding="utf-8")
    report = CanonicalBootstrapReport(
        bootstrapped=True,
        run_dir=str(run_dir),
        canonical_dir=str(canonical_dir),
        previous_version_dir=str(previous_version_dir) if previous_version_dir else None,
        width_px=image.width,
        height_px=image.height,
        resolution_m=float(update_report["resolution_m"]),
        frame_id=str(update_report["pose_frame_id"]),
        validation=validation,
    )
    (canonical_dir / "last_update_report.json").write_text(json.dumps(asdict(report), indent=2, sort_keys=True), encoding="utf-8")
    with (canonical_dir / "map_history.jsonl").open("a", encoding="utf-8") as file:
        file.write(json.dumps(asdict(report), sort_keys=True) + "\n")
    return report


def _validate_run_update(
    update_report: dict[str, object],
    metadata: dict[str, object],
    config: CanonicalUpdateConfig,
) -> dict[str, object]:
    used_scans = int(update_report.get("used_scans") or 0)
    free_cells = int(update_report.get("free_cells") or 0)
    occupied_cells = int(update_report.get("occupied_cells") or 0)
    evidence_cells = free_cells + occupied_cells
    failures: list[str] = []
    if used_scans < config.min_used_scans:
        failures.append(f"used scans {used_scans} below minimum {config.min_used_scans}")
    if evidence_cells < config.min_evidence_cells:
        failures.append(f"evidence cells {evidence_cells} below minimum {config.min_evidence_cells}")
    trajectory_length_m = float(update_report.get("trajectory_length_m") or 0.0)
    if trajectory_length_m < config.min_trajectory_length_m:
        failures.append(f"trajectory length {trajectory_length_m:.3f}m below minimum {config.min_trajectory_length_m:.3f}m")
    net_displacement_m = float(update_report.get("net_displacement_m") or 0.0)
    net_to_path_ratio = net_displacement_m / trajectory_length_m if trajectory_length_m > 0.0 else 0.0
    if "net_displacement_m" in update_report and net_to_path_ratio < config.min_net_displacement_to_path_ratio:
        failures.append(
            f"net displacement/path ratio {net_to_path_ratio:.3f} below minimum {config.min_net_displacement_to_path_ratio:.3f}"
        )
    trajectory_bbox_width_m = float(update_report.get("trajectory_bbox_width_m") or 0.0)
    trajectory_bbox_height_m = float(update_report.get("trajectory_bbox_height_m") or 0.0)
    trajectory_bbox_span_m = max(trajectory_bbox_width_m, trajectory_bbox_height_m)
    if "trajectory_bbox_width_m" in update_report and trajectory_bbox_span_m < config.min_trajectory_bbox_span_m:
        failures.append(
            f"trajectory bbox span {trajectory_bbox_span_m:.3f}m below minimum {config.min_trajectory_bbox_span_m:.3f}m"
        )
    max_pose_jump_m = float(update_report.get("max_pose_jump_m") or 0.0)
    if max_pose_jump_m > config.max_pose_jump_m:
        failures.append(f"max pose jump {max_pose_jump_m:.3f}m exceeds maximum {config.max_pose_jump_m:.3f}m")
    nonzero_command_samples = int(update_report.get("nonzero_command_samples") or 0)
    if nonzero_command_samples < config.min_nonzero_command_samples:
        failures.append(f"nonzero command samples {nonzero_command_samples} below minimum {config.min_nonzero_command_samples}")
    real_drive_command_samples = int(update_report.get("real_drive_command_samples") or 0)
    if real_drive_command_samples < config.min_real_drive_command_samples:
        failures.append(f"real drive command samples {real_drive_command_samples} below minimum {config.min_real_drive_command_samples}")
    imu_samples = int(update_report.get("imu_samples") or 0)
    if imu_samples < config.min_imu_samples:
        failures.append(f"IMU samples {imu_samples} below minimum {config.min_imu_samples}")
    active_imu_samples = int(update_report.get("active_imu_samples") or 0)
    if active_imu_samples < config.min_active_imu_samples:
        failures.append(f"active IMU motion samples {active_imu_samples} below minimum {config.min_active_imu_samples}")
    coverage_state_samples = int(update_report.get("coverage_state_samples") or 0)
    coverage_forward_state_samples = int(update_report.get("coverage_forward_state_samples") or 0)
    coverage_turn_state_samples = int(update_report.get("coverage_turn_state_samples") or 0)
    turn_to_forward_ratio = coverage_turn_state_samples / max(coverage_forward_state_samples, 1)
    if "coverage_turn_state_samples" in update_report and turn_to_forward_ratio > config.max_turn_to_forward_state_ratio:
        failures.append(
            f"turn/forward state ratio {turn_to_forward_ratio:.2f} exceeds maximum {config.max_turn_to_forward_state_ratio:.2f}"
        )
    coverage_terminal_mode = str(update_report.get("coverage_terminal_mode") or "")
    coverage_terminal_reason = str(update_report.get("coverage_terminal_reason") or "")
    coverage_terminal_fault = str(update_report.get("coverage_terminal_fault") or "")
    if "coverage_state_samples" in update_report and coverage_state_samples < 1:
        failures.append("coverage sweep state was not recorded")
    if coverage_terminal_mode == "fault" or coverage_terminal_fault:
        detail = coverage_terminal_fault or coverage_terminal_reason or "unknown"
        failures.append(f"coverage sweep ended in fault: {detail}")
    elif "coverage_terminal_mode" in update_report and coverage_terminal_mode and coverage_terminal_mode != "done":
        failures.append(f"coverage sweep terminal mode is not done: {coverage_terminal_mode}")
    if abs(float(update_report.get("resolution_m") or 0.0) - float(metadata["resolution_m"])) > 1e-6:
        failures.append("resolution does not match canonical map")
    if not update_report.get("bounds"):
        failures.append("run update report has no metric bounds")
    canonical_frame = str(metadata.get("frame_id") or "")
    update_frame = str(update_report.get("pose_frame_id") or "")
    if canonical_frame and update_frame and canonical_frame != update_frame:
        failures.append(f"frame mismatch: canonical={canonical_frame} run={update_frame}")
    if not canonical_frame:
        failures.append("canonical map has no frame_id")
    if not update_frame:
        failures.append("run update has no pose_frame_id")
    return {
        "accepted": not failures,
        "failures": failures,
        "used_scans": used_scans,
        "free_cells": free_cells,
        "occupied_cells": occupied_cells,
        "evidence_cells": evidence_cells,
        "trajectory_length_m": trajectory_length_m,
        "net_displacement_m": net_displacement_m,
        "net_displacement_to_path_ratio": net_to_path_ratio,
        "trajectory_bbox_width_m": trajectory_bbox_width_m,
        "trajectory_bbox_height_m": trajectory_bbox_height_m,
        "trajectory_bbox_span_m": trajectory_bbox_span_m,
        "max_pose_jump_m": max_pose_jump_m,
        "command_samples": int(update_report.get("command_samples") or 0),
        "nonzero_command_samples": nonzero_command_samples,
        "real_drive_command_samples": real_drive_command_samples,
        "imu_samples": imu_samples,
        "active_imu_samples": active_imu_samples,
        "coverage_state_samples": coverage_state_samples,
        "coverage_forward_state_samples": coverage_forward_state_samples,
        "coverage_turn_state_samples": coverage_turn_state_samples,
        "coverage_turn_to_forward_ratio": turn_to_forward_ratio,
        "coverage_terminal_mode": coverage_terminal_mode,
        "coverage_terminal_reason": coverage_terminal_reason,
        "coverage_terminal_fault": coverage_terminal_fault,
        "canonical_frame_id": canonical_frame,
        "run_pose_frame_id": update_frame,
    }


def _validate_run_update_for_bootstrap(
    update_report: dict[str, object],
    config: CanonicalUpdateConfig,
) -> dict[str, object]:
    metadata = {
        "resolution_m": update_report.get("resolution_m"),
        "frame_id": update_report.get("pose_frame_id"),
    }
    validation = _validate_run_update(update_report, metadata, config)
    failures = [failure for failure in validation["failures"] if failure != "canonical map has no frame_id"]
    if not update_report.get("pose_frame_id"):
        failures.append("run update has no pose_frame_id")
    validation = {**validation, "accepted": not failures, "failures": failures}
    return validation


def _read_existing_dimensions(canonical_dir: Path) -> tuple[int, int]:
    metadata_path = canonical_dir / "map.json"
    if not metadata_path.exists():
        return 0, 0
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    return int(metadata.get("width_px") or 0), int(metadata.get("height_px") or 0)


def _archive_current_canonical(canonical_dir: Path, versions_dir: Path | None) -> Path | None:
    if not (canonical_dir / "map.png").exists() or not (canonical_dir / "map.json").exists():
        return None
    versions_dir = versions_dir or canonical_dir.parent / "versions"
    version_dir = versions_dir / time.strftime("canonical_%Y%m%d_%H%M%S")
    version_dir.mkdir(parents=True, exist_ok=False)
    for name in ("map.png", "map.json", "source_report.json", "annotations.json", "last_update_report.json"):
        source = canonical_dir / name
        if source.exists():
            shutil.copy2(source, version_dir / name)
    return version_dir


def _is_free_pixel(color: tuple[int, int, int]) -> bool:
    red, green, blue = color
    return red >= 230 and green >= 230 and blue >= 230


def _is_occupied_pixel(color: tuple[int, int, int]) -> bool:
    red, green, blue = color
    return red >= 150 and green <= 90 and blue <= 90


def _is_unknown_pixel(color: tuple[int, int, int]) -> bool:
    return not _is_free_pixel(color) and not _is_occupied_pixel(color)


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] not in ("export", "promote-run-update", "bootstrap-run-update", "-h", "--help"):
        argv = ["export", *argv]
    parser = argparse.ArgumentParser(description="Export or continuously update the current canonical SN15 map.")
    subparsers = parser.add_subparsers(dest="command")
    export_parser = subparsers.add_parser("export", help="Export a generated survey floor map as canonical")
    export_parser.add_argument("survey_dir", type=Path)
    export_parser.add_argument("--output", type=Path, default=Path("data/maps/current"))
    export_parser.add_argument("--rotation-deg", type=float, default=0.0)
    export_parser.add_argument("--scale", type=float, default=1.0)
    export_parser.add_argument("--origin-x-m", type=float, default=0.0)
    export_parser.add_argument("--origin-y-m", type=float, default=0.0)
    export_parser.add_argument("--yaw-offset-deg", type=float, default=0.0)
    update_parser = subparsers.add_parser("promote-run-update", help="Validate and merge one run map update into canonical")
    update_parser.add_argument("run_dir", type=Path)
    update_parser.add_argument("--canonical-dir", type=Path, default=Path("data/maps/current"))
    update_parser.add_argument("--versions-dir", type=Path)
    update_parser.add_argument("--min-used-scans", type=int, default=10)
    update_parser.add_argument("--min-evidence-cells", type=int, default=100)
    update_parser.add_argument("--min-trajectory-length-m", type=float, default=0.05)
    update_parser.add_argument("--min-nonzero-command-samples", type=int, default=3)
    update_parser.add_argument("--min-real-drive-command-samples", type=int, default=3)
    update_parser.add_argument("--min-imu-samples", type=int, default=10)
    update_parser.add_argument("--min-active-imu-samples", type=int, default=3)
    update_parser.add_argument("--max-pose-jump-m", type=float, default=0.50)
    bootstrap_parser = subparsers.add_parser("bootstrap-run-update", help="Create a new canonical map from one validated run map update")
    bootstrap_parser.add_argument("run_dir", type=Path)
    bootstrap_parser.add_argument("--canonical-dir", type=Path, default=Path("data/maps/current"))
    bootstrap_parser.add_argument("--versions-dir", type=Path)
    bootstrap_parser.add_argument("--min-used-scans", type=int, default=10)
    bootstrap_parser.add_argument("--min-evidence-cells", type=int, default=100)
    bootstrap_parser.add_argument("--min-trajectory-length-m", type=float, default=1.0)
    bootstrap_parser.add_argument("--min-nonzero-command-samples", type=int, default=3)
    bootstrap_parser.add_argument("--min-real-drive-command-samples", type=int, default=3)
    bootstrap_parser.add_argument("--min-imu-samples", type=int, default=10)
    bootstrap_parser.add_argument("--min-active-imu-samples", type=int, default=3)
    bootstrap_parser.add_argument("--max-pose-jump-m", type=float, default=0.50)
    args = parser.parse_args(argv)

    if args.command in (None, "export"):
        if args.command is None and not hasattr(args, "survey_dir"):
            parser.error("a command is required")
        report = export_canonical_map(
            args.survey_dir,
            args.output,
            MapAlignment(
                rotation_deg=args.rotation_deg,
                scale=args.scale,
                origin_x_m=args.origin_x_m,
                origin_y_m=args.origin_y_m,
                yaw_offset_deg=args.yaw_offset_deg,
            ),
        )
    elif args.command == "promote-run-update":
        report = promote_run_map_update_to_canonical(
            args.run_dir,
            args.canonical_dir,
            versions_dir=args.versions_dir,
            config=CanonicalUpdateConfig(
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
    elif args.command == "bootstrap-run-update":
        report = bootstrap_canonical_from_run_map_update(
            args.run_dir,
            args.canonical_dir,
            versions_dir=args.versions_dir,
            config=CanonicalUpdateConfig(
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
    else:
        parser.error(f"unsupported command: {args.command}")
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0


def promote_run_update_main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    return main(["promote-run-update", *argv])


def bootstrap_run_update_main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    return main(["bootstrap-run-update", *argv])


if __name__ == "__main__":
    raise SystemExit(main())
