from __future__ import annotations

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from PIL import Image

from sn15_mapping.run_map_updater import (
    RunMapUpdateConfig,
    complete_run_map_update_main,
    load_run_mapping_events,
    update_map_from_run_events,
)


class RunMapUpdaterTests(TestCase):
    def test_loads_vslam_odometry_and_obstacle_scans(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir)
            events = run_dir / "events.jsonl"
            _write_jsonl(
                events,
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _scan_event(1.5, [1.0, math.inf]),
                    _odom_event(2.0, 1.0, 0.0, math.pi / 2.0),
                ],
            )

            poses, scans = load_run_mapping_events(events)

            self.assertEqual(len(poses), 2)
            self.assertEqual(len(scans), 1)
            self.assertAlmostEqual(poses[1].yaw_rad, math.pi / 2.0)
            self.assertEqual(scans[0].frame_id, "base_link")

    def test_updates_map_from_recorded_run_events(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir) / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _cmd_vel_event(1.05, 0.05, 0.0),
                    _drive_bridge_state_event(1.06, 0.05, 0.0),
                    _imu_event(1.08),
                    _scan_event(1.1, [1.0, math.inf, 0.8]),
                    _odom_event(2.0, 0.5, 0.0, 0.0),
                    _coverage_state_event(2.05, "forward", "forward"),
                    _cmd_vel_event(1.85, 0.05, 0.0),
                    _drive_bridge_state_event(1.86, 0.05, 0.0),
                    _imu_event(1.88),
                    _scan_event(1.9, [1.1, math.inf, 0.7]),
                    _odom_event(3.0, 1.0, 0.0, 0.0),
                    _coverage_state_event(3.1, "done", "distance_cap"),
                ],
            )

            report = update_map_from_run_events(
                run_dir,
                run_dir / "map_update",
                RunMapUpdateConfig(resolution_m=0.1, margin_m=0.2, max_range_m=1.2, occupied_threshold=1),
            )

            self.assertEqual(report.used_scans, 2)
            self.assertGreater(report.free_cells, 0)
            self.assertGreater(report.occupied_cells, 0)
            self.assertEqual(report.pose_frame_id, "odom")
            self.assertGreater(report.trajectory_length_m, 0.0)
            self.assertGreater(report.evidence_density, 0.0)
            self.assertEqual(report.command_samples, 2)
            self.assertEqual(report.nonzero_command_samples, 2)
            self.assertEqual(report.real_drive_command_samples, 2)
            self.assertEqual(report.imu_samples, 2)
            self.assertEqual(report.active_imu_samples, 2)
            self.assertEqual(report.coverage_state_samples, 2)
            self.assertEqual(report.coverage_forward_state_samples, 1)
            self.assertEqual(report.coverage_turn_state_samples, 0)
            self.assertEqual(report.coverage_terminal_mode, "done")
            self.assertEqual(report.coverage_terminal_reason, "distance_cap")
            self.assertAlmostEqual(report.net_displacement_m, 1.0)
            self.assertAlmostEqual(report.trajectory_bbox_width_m, 1.0)
            self.assertAlmostEqual(report.trajectory_bbox_height_m, 0.0)
            self.assertAlmostEqual(report.max_pose_jump_m, 0.5)
            self.assertTrue(Path(report.map_image).exists())
            self.assertTrue(Path(report.evidence_json).exists())
            self.assertEqual(Image.open(report.map_image).mode, "RGB")

    def test_counts_linear_acceleration_delta_as_active_imu_motion(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir) / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _imu_event(1.05, gyro_z=0.0, accel_x=0.0),
                    _cmd_vel_event(1.1, 0.05, 0.0),
                    _drive_bridge_state_event(1.11, 0.05, 0.0),
                    _scan_event(1.2, [1.0, math.inf, 0.8]),
                    _imu_event(1.25, gyro_z=0.0, accel_x=0.4),
                    _odom_event(2.0, 0.5, 0.0, 0.0),
                    _scan_event(2.1, [1.1, math.inf, 0.7]),
                    _odom_event(3.0, 1.0, 0.0, 0.0),
                    _coverage_state_event(3.1, "done", "distance_cap"),
                ],
            )

            report = update_map_from_run_events(run_dir, run_dir / "map_update", RunMapUpdateConfig(resolution_m=0.1))

            self.assertEqual(report.imu_samples, 2)
            self.assertEqual(report.active_imu_samples, 1)

    def test_can_anchor_restart_run_to_previous_canonical_pose(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir) / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _cmd_vel_event(1.05, 0.05, 0.0),
                    _drive_bridge_state_event(1.06, 0.05, 0.0),
                    _imu_event(1.08),
                    _scan_event(1.1, [1.0, math.inf, 0.8]),
                    _odom_event(2.0, 1.0, 0.0, 0.0),
                    _coverage_state_event(2.05, "done", "distance_cap"),
                ],
            )

            report = update_map_from_run_events(
                run_dir,
                run_dir / "map_update",
                RunMapUpdateConfig(
                    resolution_m=0.1,
                    margin_m=0.2,
                    max_range_m=1.0,
                    occupied_threshold=1,
                    anchor_start_x_m=10.0,
                    anchor_start_y_m=20.0,
                    anchor_start_yaw_rad=math.pi / 2.0,
                ),
            )
            evidence = json.loads((run_dir / "map_update" / "run_map_update_report.json").read_text(encoding="utf-8"))
            bounds = evidence["bounds"]

            self.assertEqual(report.used_scans, 1)
            self.assertAlmostEqual(report.net_displacement_m, 1.0)
            self.assertGreater(bounds["min_x_m"], 8.0)
            self.assertGreater(bounds["min_y_m"], 18.0)
            self.assertLess(bounds["max_x_m"], 12.0)
            self.assertLess(bounds["max_y_m"], 22.0)

    def test_skips_non_base_link_scans(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir) / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _scan_event(1.5, [1.0], frame_id="oak_camera_frame"),
                    _odom_event(2.0, 0.5, 0.0, 0.0),
                ],
            )

            report = update_map_from_run_events(run_dir, run_dir / "map_update", RunMapUpdateConfig(resolution_m=0.1))

            self.assertEqual(report.used_scans, 0)
            self.assertEqual(report.skipped_scans, 1)
            self.assertEqual(report.occupied_cells, 0)

    def test_rejects_runs_without_scan_events(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir) / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _odom_event(2.0, 0.5, 0.0, 0.0),
                ],
            )

            with self.assertRaisesRegex(ValueError, "no recorded obstacle scans"):
                update_map_from_run_events(run_dir, run_dir / "map_update")

    def test_complete_run_map_update_cli_builds_and_promotes(self) -> None:
        with TemporaryDirectory() as tmpdir:
            root = Path(tmpdir)
            run_dir = root / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _cmd_vel_event(1.05, 0.05, 0.0),
                    _drive_bridge_state_event(1.06, 0.05, 0.0),
                    _imu_event(1.08),
                    _scan_event(1.1, [1.0, math.inf, 0.8]),
                    _odom_event(2.0, 0.5, 0.0, 0.0),
                    _cmd_vel_event(1.85, 0.05, 0.0),
                    _drive_bridge_state_event(1.86, 0.05, 0.0),
                    _imu_event(1.88),
                    _scan_event(1.9, [1.1, math.inf, 0.7]),
                    _odom_event(3.0, 1.0, 0.0, 0.0),
                    _coverage_state_event(3.1, "done", "distance_cap"),
                ],
            )
            canonical = root / "current"
            canonical.mkdir()
            Image.new("RGB", (40, 40), (172, 181, 188)).save(canonical / "map.png")
            (canonical / "map.json").write_text(
                '{"width_px": 40, "height_px": 40, "resolution_m": 0.1, "origin_x_m": -2.0, "origin_y_m": -2.0, "frame_id": "odom"}',
                encoding="utf-8",
            )

            result = complete_run_map_update_main(
                [
                    str(run_dir),
                    "--canonical-dir",
                    str(canonical),
                    "--resolution",
                    "0.1",
                    "--min-used-scans",
                    "1",
                    "--min-evidence-cells",
                    "1",
                    "--min-trajectory-length-m",
                    "0.1",
                    "--min-nonzero-command-samples",
                    "1",
                    "--min-real-drive-command-samples",
                    "1",
                    "--min-imu-samples",
                    "1",
                    "--min-active-imu-samples",
                    "1",
                ]
            )

            self.assertEqual(result, 0)
            self.assertTrue((run_dir / "map_update" / "run_map_update.png").exists())
            self.assertTrue((canonical / "last_update_report.json").exists())

    def test_records_faulted_coverage_terminal_state_for_rejection(self) -> None:
        with TemporaryDirectory() as tmpdir:
            run_dir = Path(tmpdir) / "run"
            run_dir.mkdir()
            _write_jsonl(
                run_dir / "events.jsonl",
                [
                    _odom_event(1.0, 0.0, 0.0, 0.0),
                    _cmd_vel_event(1.05, 0.0, 0.18),
                    _drive_bridge_state_event(1.06, 0.0, 0.18),
                    _imu_event(1.08, gyro_z=0.12),
                    _scan_event(1.1, [1.0, math.inf, 0.8]),
                    _odom_event(2.0, 0.01, 0.0, 0.01),
                    _coverage_state_event(2.1, "fault", "vslam_turn_not_tracking", "VSLAM yaw did not track commanded turn"),
                    _scan_event(2.2, [1.1, math.inf, 0.7]),
                    _odom_event(3.0, 0.02, 0.0, 0.02),
                ],
            )

            report = update_map_from_run_events(run_dir, run_dir / "map_update", RunMapUpdateConfig(resolution_m=0.1))

            self.assertEqual(report.coverage_state_samples, 1)
            self.assertEqual(report.coverage_terminal_mode, "fault")
            self.assertEqual(report.coverage_terminal_reason, "vslam_turn_not_tracking")
            self.assertIn("VSLAM yaw", report.coverage_terminal_fault)


def _write_jsonl(path: Path, rows: list[dict[str, object]]) -> None:
    path.write_text("\n".join(json.dumps(row, sort_keys=True) for row in rows) + "\n", encoding="utf-8")


def _odom_event(timestamp_s: float, x_m: float, y_m: float, yaw_rad: float) -> dict[str, object]:
    return {
        "wall_time_s": timestamp_s,
        "event": "vslam_odometry",
        "payload": {
            "position": {"x": x_m, "y": y_m, "z": 0.0},
            "frame_id": "odom",
            "orientation": {
                "x": 0.0,
                "y": 0.0,
                "z": math.sin(yaw_rad / 2.0),
                "w": math.cos(yaw_rad / 2.0),
            },
        },
    }


def _scan_event(timestamp_s: float, ranges: list[float], frame_id: str = "base_link") -> dict[str, object]:
    return {
        "wall_time_s": timestamp_s,
        "event": "obstacle_scan",
        "payload": {
            "frame_id": frame_id,
            "angle_min": -0.4,
            "angle_increment": 0.4,
            "range_min": 0.2,
            "range_max": 3.0,
            "ranges": ranges,
        },
    }


def _cmd_vel_event(timestamp_s: float, linear_x: float, angular_z: float) -> dict[str, object]:
    return {
        "wall_time_s": timestamp_s,
        "event": "cmd_vel",
        "payload": {
            "linear": {"x": linear_x, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": angular_z},
        },
    }


def _imu_event(timestamp_s: float, *, gyro_z: float = 0.12, accel_x: float = 0.0) -> dict[str, object]:
    return {
        "wall_time_s": timestamp_s,
        "event": "imu",
        "payload": {
            "frame_id": "oak_imu_frame",
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            "angular_velocity": {"x": 0.0, "y": 0.0, "z": gyro_z},
            "linear_acceleration": {"x": accel_x, "y": 0.0, "z": 9.81},
        },
    }


def _drive_bridge_state_event(timestamp_s: float, linear_x: float, angular_z: float, backend: str = "canalystii") -> dict[str, object]:
    return {
        "wall_time_s": timestamp_s,
        "event": "drive_bridge_state",
        "payload": {
            "event": "cmd_vel",
            "result": {
                "accepted": True,
                "reason": "sent",
                "linear_mps": linear_x,
                "angular_radps": angular_z,
                "backend": backend,
                "armed": True,
                "estopped": False,
                "faulted": False,
            },
        },
    }


def _coverage_state_event(timestamp_s: float, mode: str, reason: str, fault: str = "") -> dict[str, object]:
    return {
        "wall_time_s": timestamp_s,
        "event": "coverage_sweep_state",
        "payload": {
            "reason": reason,
            "state": {
                "mode": mode,
                "fault": fault,
            },
        },
    }
