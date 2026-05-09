from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable, Protocol

from sn15_navigation.geometry import normalize_angle
from sn15_vslam.exporter import export_vslam_dataset


@dataclass(frozen=True)
class PoseSample:
    timestamp_s: float
    x_m: float
    y_m: float
    yaw_rad: float
    quality: str = "ok"
    source: str = ""
    confidence: float | None = None
    inlier_features: int | None = None


@dataclass(frozen=True)
class BackendQualityGate:
    min_successful_steps: int = 20
    min_avg_inliers: float = 20.0
    max_rejected_fraction: float = 0.35
    max_loop_error_m: float = 1.5
    max_loop_error_ratio: float = 0.25
    min_trajectory_length_m: float = 0.5


@dataclass(frozen=True)
class PoseBackendResult:
    backend: str
    available: bool
    usable: bool
    reason: str
    poses: tuple[PoseSample, ...]
    metrics: dict[str, float | int | str | None]
    output_dir: str | None = None


class PoseBackend(Protocol):
    name: str

    def estimate(self, dataset_dir: Path, output_dir: Path, gate: BackendQualityGate) -> PoseBackendResult:
        ...


class IsaacRosVisualSlamBackend:
    name = "isaac_ros_vslam"

    def estimate(self, dataset_dir: Path, output_dir: Path, gate: BackendQualityGate) -> PoseBackendResult:
        target = output_dir / self.name
        export_report = export_vslam_dataset(dataset_dir, target / "dataset")
        command = os.environ.get("SN15_ISAAC_VSLAM_COMMAND", "").strip()
        if not command:
            reason = _isaac_availability_reason()
            report = PoseBackendResult(
                backend=self.name,
                available=reason == "available",
                usable=False,
                reason=(
                    "Isaac ROS Visual SLAM dataset exported, but no runner command is configured. "
                    "Set SN15_ISAAC_VSLAM_COMMAND to a command that writes vslam_trajectory.json."
                    if reason == "available"
                    else reason
                ),
                poses=(),
                metrics={"exported_frame_sets": export_report.frame_sets, "imu_samples": export_report.imu_samples},
                output_dir=str(target),
            )
            _write_backend_report(target, report)
            return report

        target.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        env["SN15_VSLAM_DATASET"] = str((target / "dataset").resolve())
        env["SN15_VSLAM_OUTPUT"] = str(target.resolve())
        completed = subprocess.run(command, shell=True, cwd=str(dataset_dir), env=env, text=True, capture_output=True, timeout=3600)
        if completed.returncode != 0:
            report = PoseBackendResult(
                backend=self.name,
                available=True,
                usable=False,
                reason=f"Isaac ROS VSLAM command failed with exit code {completed.returncode}: {completed.stderr[-500:]}",
                poses=(),
                metrics={"exported_frame_sets": export_report.frame_sets, "imu_samples": export_report.imu_samples},
                output_dir=str(target),
            )
            _write_backend_report(target, report)
            return report

        trajectory_path = target / "vslam_trajectory.json"
        if not trajectory_path.exists():
            report = PoseBackendResult(
                backend=self.name,
                available=True,
                usable=False,
                reason="Isaac ROS VSLAM command completed but did not write vslam_trajectory.json.",
                poses=(),
                metrics={"exported_frame_sets": export_report.frame_sets, "imu_samples": export_report.imu_samples},
                output_dir=str(target),
            )
            _write_backend_report(target, report)
            return report

        poses = tuple(_load_pose_samples(trajectory_path, self.name))
        metrics = _pose_metrics(poses) | {"exported_frame_sets": export_report.frame_sets, "imu_samples": export_report.imu_samples}
        usable, reason = _quality_result(metrics, gate)
        report = PoseBackendResult(self.name, True, usable, reason, poses, metrics, str(target))
        _write_backend_report(target, report)
        return report


def estimate_isaac_pose_track(
    dataset_dir: Path,
    output_dir: Path,
    gate: BackendQualityGate | None = None,
) -> tuple[PoseBackendResult, tuple[PoseBackendResult, ...]]:
    quality_gate = gate or BackendQualityGate()
    output_dir.mkdir(parents=True, exist_ok=True)
    result = IsaacRosVisualSlamBackend().estimate(dataset_dir, output_dir, quality_gate)
    _write_selection(output_dir, result, [result])
    return result, (result,)


def resample_pose_samples(poses: Iterable[PoseSample], query_times_s: Iterable[float]):
    from sn15_mapping.survey_mapper import Pose2D

    samples = sorted(poses, key=lambda pose: pose.timestamp_s)
    query_times = sorted(float(value) for value in query_times_s)
    if not query_times:
        return []
    if not samples:
        return [Pose2D(timestamp_s=t, x_m=0.0, y_m=0.0, yaw_rad=0.0) for t in query_times]
    result: list[Pose2D] = []
    idx = 0
    for query_time in query_times:
        while idx + 1 < len(samples) and samples[idx + 1].timestamp_s < query_time:
            idx += 1
        if idx + 1 >= len(samples):
            pose = samples[-1]
            result.append(Pose2D(query_time, pose.x_m, pose.y_m, pose.yaw_rad))
            continue
        a = samples[idx]
        b = samples[idx + 1]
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


def _quality_result(metrics: dict[str, float | int | str | None], gate: BackendQualityGate) -> tuple[bool, str]:
    successful = int(metrics.get("successful_steps") or 0)
    rejected_fraction = float(metrics.get("rejected_fraction") or 0.0)
    avg_inliers_raw = metrics.get("avg_inliers")
    avg_inliers = float(avg_inliers_raw or 0.0)
    length = float(metrics.get("trajectory_length_m") or 0.0)
    loop_error = metrics.get("loop_error_m")
    if successful < gate.min_successful_steps:
        return False, f"too few successful visual steps: {successful}"
    if avg_inliers_raw is not None and avg_inliers < gate.min_avg_inliers:
        return False, f"average inliers too low: {avg_inliers:.1f}"
    if rejected_fraction > gate.max_rejected_fraction:
        return False, f"rejected fraction too high: {rejected_fraction:.3f}"
    if length < gate.min_trajectory_length_m:
        return False, f"trajectory too short: {length:.2f} m"
    if loop_error is not None:
        loop = float(loop_error)
        ratio = loop / max(length, 1e-9)
        if loop > gate.max_loop_error_m and ratio > gate.max_loop_error_ratio:
            return False, f"loop error too high: {loop:.2f} m ({ratio:.2%} of trajectory)"
    return True, "quality gates passed"


def _pose_metrics(poses: Iterable[PoseSample]) -> dict[str, float | int | str | None]:
    samples = tuple(poses)
    length = sum(math.hypot(b.x_m - a.x_m, b.y_m - a.y_m) for a, b in zip(samples, samples[1:]))
    loop_error = math.hypot(samples[-1].x_m - samples[0].x_m, samples[-1].y_m - samples[0].y_m) if len(samples) > 1 else None
    return {
        "poses": len(samples),
        "successful_steps": sum(1 for pose in samples if pose.quality in ("ok", "tracked")),
        "rejected_steps": sum(1 for pose in samples if pose.quality == "rejected"),
        "rejected_fraction": (
            sum(1 for pose in samples if pose.quality == "rejected") / max(1, len(samples) - 1)
        ),
        "trajectory_length_m": length,
        "loop_error_m": loop_error,
    }


def _load_pose_samples(path: Path, source: str) -> list[PoseSample]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    samples = raw.get("poses", raw) if isinstance(raw, dict) else raw
    return [
        PoseSample(
            timestamp_s=float(item["timestamp_s"]),
            x_m=float(item["x_m"]),
            y_m=float(item["y_m"]),
            yaw_rad=float(item.get("yaw_rad", item.get("yaw", 0.0))),
            quality=str(item.get("quality", "tracked")),
            source=source,
            confidence=item.get("confidence"),
            inlier_features=item.get("inlier_features"),
        )
        for item in samples
    ]


def _isaac_availability_reason() -> str:
    if shutil.which("ros2") is None:
        return "ROS 2 executable not found; Isaac ROS Visual SLAM cannot run on this host yet."
    try:
        completed = subprocess.run(
            ["ros2", "pkg", "prefix", "isaac_ros_visual_slam"],
            text=True,
            capture_output=True,
            timeout=10,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return f"could not query ROS 2 package index: {exc}"
    if completed.returncode != 0:
        return "isaac_ros_visual_slam package not found in ROS 2 environment."
    return "available"


def _write_backend_report(output_dir: Path, result: PoseBackendResult) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    payload = asdict(result)
    payload["poses"] = [asdict(pose) for pose in result.poses]
    (output_dir / "backend_report.json").write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


def _write_selection(output_dir: Path, selected: PoseBackendResult, results: list[PoseBackendResult]) -> None:
    payload = {
        "selected_backend": selected.backend,
        "selected_reason": selected.reason,
        "results": [
            {
                "backend": result.backend,
                "available": result.available,
                "usable": result.usable,
                "reason": result.reason,
                "metrics": result.metrics,
                "output_dir": result.output_dir,
            }
            for result in results
        ],
    }
    (output_dir / "pose_backend_selection.json").write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run the required Isaac ROS Visual SLAM pose backend for an SN15 survey.")
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--max-loop-error-m", type=float, default=1.5)
    parser.add_argument("--max-loop-error-ratio", type=float, default=0.25)
    args = parser.parse_args(argv)

    selected, results = estimate_isaac_pose_track(
        args.dataset_dir,
        args.output or (args.dataset_dir / "pose_backends"),
        BackendQualityGate(max_loop_error_m=args.max_loop_error_m, max_loop_error_ratio=args.max_loop_error_ratio),
    )
    print(json.dumps({"selected": selected.backend, "reason": selected.reason, "results": [asdict(result) for result in results]}, indent=2, sort_keys=True))
    return 0 if selected.usable else 2


if __name__ == "__main__":
    raise SystemExit(main())
