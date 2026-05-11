from __future__ import annotations

import json
import tempfile
from pathlib import Path
from unittest import TestCase

from PIL import Image

from sn15_mapping.canonical_map import (
    CanonicalUpdateConfig,
    MapAlignment,
    bootstrap_canonical_from_run_map_update,
    export_canonical_map,
    promote_run_map_update_to_canonical,
)


class CanonicalMapTests(TestCase):
    def test_exports_canonical_map_metadata_and_image(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            survey = root / "survey"
            floor_map = survey / "floor_map"
            floor_map.mkdir(parents=True)
            Image.new("RGB", (10, 8), (236, 239, 241)).save(floor_map / "floor_map.png")
            (floor_map / "floor_map_report.json").write_text('{"resolution_m": 0.05}', encoding="utf-8")

            report = export_canonical_map(survey, root / "current", MapAlignment(scale=2.0, rotation_deg=90.0))

            metadata = json.loads(Path(report.map_metadata).read_text(encoding="utf-8"))
            self.assertEqual(metadata["source_survey"], "survey")
            self.assertAlmostEqual(metadata["resolution_m"], 0.025)
            self.assertTrue(Path(report.map_image).exists())

    def test_promotes_valid_run_update_into_canonical_with_version_backup(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (6, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                json.dumps(
                    {
                        "format": "sn15_canonical_occupancy_map_v1",
                        "image": "map.png",
                        "width_px": 6,
                        "height_px": 4,
                        "resolution_m": 0.05,
                        "origin_x_m": 0.0,
                        "origin_y_m": 0.0,
                        "frame_id": "odom",
                        "source_survey": "base",
                    }
                ),
                encoding="utf-8",
            )
            run_update = root / "run_a" / "map_update"
            run_update.mkdir(parents=True)
            update = Image.new("RGB", (3, 2), (172, 181, 188))
            update.putpixel((0, 0), (242, 246, 248))
            update.putpixel((1, 0), (188, 48, 48))
            update.save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 12,
                        "free_cells": 1,
                        "occupied_cells": 1,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 0.5,
                        "command_samples": 4,
                        "nonzero_command_samples": 4,
                        "real_drive_command_samples": 4,
                        "imu_samples": 12,
                        "active_imu_samples": 4,
                        "width_px": 3,
                        "height_px": 2,
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.15, "min_y_m": 0.0, "max_y_m": 0.10},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(
                root / "run_a",
                current,
                versions_dir=root / "versions",
                config=CanonicalUpdateConfig(
                    min_used_scans=1,
                    min_evidence_cells=1,
                    min_trajectory_length_m=0.1,
                    min_nonzero_command_samples=1,
                    min_real_drive_command_samples=1,
                    min_imu_samples=1,
                    min_active_imu_samples=1,
                    log_odds_hit=1.3,
                    log_odds_miss=-0.9,
                ),
            )

            self.assertTrue(report.promoted)
            self.assertTrue(Path(report.previous_version_dir or "").exists())
            colors = set(Image.open(current / "map.png").convert("RGB").getdata())
            self.assertIn((242, 246, 248), colors)
            self.assertIn((188, 48, 48), colors)
            metadata = json.loads((current / "map.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["last_update_run"], "run_a")
            self.assertEqual(metadata["probabilistic_fusion"]["representation"], "bounded_log_odds")
            self.assertTrue((current / "log_odds_grid.json").exists())

    def test_log_odds_fusion_requires_repeated_hits_and_can_clear_stale_occupied_cells(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (3, 1), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                json.dumps(
                    {
                        "format": "sn15_canonical_occupancy_map_v1",
                        "image": "map.png",
                        "width_px": 3,
                        "height_px": 1,
                        "resolution_m": 0.05,
                        "origin_x_m": 0.0,
                        "origin_y_m": 0.0,
                        "frame_id": "odom",
                    }
                ),
                encoding="utf-8",
            )

            hit_update = root / "run_hit" / "map_update"
            hit_update.mkdir(parents=True)
            hit = Image.new("RGB", (3, 1), (172, 181, 188))
            hit.putpixel((1, 0), (188, 48, 48))
            hit.save(hit_update / "run_map_update.png")
            _write_valid_update_report(hit_update / "run_map_update_report.json")

            config = CanonicalUpdateConfig(
                min_used_scans=1,
                min_evidence_cells=1,
                min_trajectory_length_m=0.1,
                min_nonzero_command_samples=1,
                min_real_drive_command_samples=1,
                min_imu_samples=1,
                min_active_imu_samples=1,
            )
            first = promote_run_map_update_to_canonical(root / "run_hit", current, config=config)
            self.assertTrue(first.promoted)
            self.assertEqual(first.updated_occupied_cells, 0)
            self.assertNotIn((188, 48, 48), set(Image.open(current / "map.png").convert("RGB").getdata()))

            second = promote_run_map_update_to_canonical(root / "run_hit", current, config=config)
            self.assertEqual(second.updated_occupied_cells, 1)
            self.assertIn((188, 48, 48), set(Image.open(current / "map.png").convert("RGB").getdata()))

            free_update = root / "run_free" / "map_update"
            free_update.mkdir(parents=True)
            free = Image.new("RGB", (3, 1), (172, 181, 188))
            free.putpixel((1, 0), (242, 246, 248))
            free.save(free_update / "run_map_update.png")
            _write_valid_update_report(free_update / "run_map_update_report.json")

            cleared = promote_run_map_update_to_canonical(root / "run_free", current, config=config)
            promote_run_map_update_to_canonical(root / "run_free", current, config=config)

            self.assertGreaterEqual(cleared.cleared_occupied_cells, 1)
            self.assertNotIn((188, 48, 48), set(Image.open(current / "map.png").convert("RGB").getdata()))

    def test_rejects_weak_run_update_without_overwriting_canonical(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0, "frame_id": "odom"}',
                encoding="utf-8",
            )
            run_update = root / "run_b" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (1, 1), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 1,
                        "free_cells": 1,
                        "occupied_cells": 0,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 0.0,
                        "command_samples": 0,
                        "nonzero_command_samples": 0,
                        "real_drive_command_samples": 0,
                        "imu_samples": 0,
                        "active_imu_samples": 0,
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.05, "min_y_m": 0.0, "max_y_m": 0.05},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(root / "run_b", current)

            self.assertFalse(report.promoted)
            self.assertIn("used scans", str(report.validation["failures"]))
            self.assertFalse((current / "last_update_report.json").exists())

    def test_rejects_run_update_frame_mismatch(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0, "frame_id": "map"}',
                encoding="utf-8",
            )
            run_update = root / "run_c" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (2, 2), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 10,
                        "free_cells": 4,
                        "occupied_cells": 0,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 0.5,
                        "command_samples": 4,
                        "nonzero_command_samples": 4,
                        "real_drive_command_samples": 4,
                        "imu_samples": 12,
                        "active_imu_samples": 4,
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.10, "min_y_m": 0.0, "max_y_m": 0.10},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(
                root / "run_c",
                current,
                config=CanonicalUpdateConfig(
                    min_used_scans=1,
                    min_evidence_cells=1,
                    min_trajectory_length_m=0.1,
                    min_nonzero_command_samples=1,
                    min_real_drive_command_samples=1,
                    min_imu_samples=1,
                    min_active_imu_samples=1,
                ),
            )

            self.assertFalse(report.promoted)
            self.assertIn("frame mismatch", str(report.validation["failures"]))

    def test_rejects_stationary_vslam_drift_without_motion_and_imu_evidence(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0, "frame_id": "odom"}',
                encoding="utf-8",
            )
            run_update = root / "run_drift" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (3, 3), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 50,
                        "free_cells": 100,
                        "occupied_cells": 10,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 1.0,
                        "command_samples": 100,
                        "nonzero_command_samples": 0,
                        "real_drive_command_samples": 0,
                        "imu_samples": 0,
                        "active_imu_samples": 0,
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.15, "min_y_m": 0.0, "max_y_m": 0.15},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(root / "run_drift", current)

            self.assertFalse(report.promoted)
            failures = str(report.validation["failures"])
            self.assertIn("nonzero command samples", failures)
            self.assertIn("real drive command samples", failures)
            self.assertIn("IMU samples", failures)
            self.assertIn("active IMU motion samples", failures)

    def test_rejects_run_update_with_large_pose_jump(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0, "frame_id": "odom"}',
                encoding="utf-8",
            )
            run_update = root / "run_jump" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (3, 3), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 50,
                        "free_cells": 100,
                        "occupied_cells": 10,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 2.0,
                        "max_pose_jump_m": 1.2,
                        "command_samples": 100,
                        "nonzero_command_samples": 60,
                        "real_drive_command_samples": 60,
                        "imu_samples": 80,
                        "active_imu_samples": 20,
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.15, "min_y_m": 0.0, "max_y_m": 0.15},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(root / "run_jump", current)

            self.assertFalse(report.promoted)
            self.assertIn("max pose jump", str(report.validation["failures"]))

    def test_rejects_faulted_coverage_sweep_update(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0, "frame_id": "odom"}',
                encoding="utf-8",
            )
            run_update = root / "run_fault" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (3, 3), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 50,
                        "free_cells": 100,
                        "occupied_cells": 10,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 1.0,
                        "max_pose_jump_m": 0.01,
                        "command_samples": 100,
                        "nonzero_command_samples": 60,
                        "real_drive_command_samples": 60,
                        "imu_samples": 80,
                        "active_imu_samples": 20,
                        "coverage_state_samples": 15,
                        "coverage_terminal_mode": "fault",
                        "coverage_terminal_reason": "vslam_turn_not_tracking",
                        "coverage_terminal_fault": "VSLAM yaw did not track commanded turn",
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.15, "min_y_m": 0.0, "max_y_m": 0.15},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(root / "run_fault", current)

            self.assertFalse(report.promoted)
            self.assertIn("coverage sweep ended in fault", str(report.validation["failures"]))

    def test_rejects_spin_dominated_coverage_update(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0, "frame_id": "odom"}',
                encoding="utf-8",
            )
            run_update = root / "run_spin" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (3, 3), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 80,
                        "free_cells": 400,
                        "occupied_cells": 60,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 4.0,
                        "net_displacement_m": 0.18,
                        "trajectory_bbox_width_m": 0.35,
                        "trajectory_bbox_height_m": 0.30,
                        "max_pose_jump_m": 0.01,
                        "command_samples": 500,
                        "nonzero_command_samples": 450,
                        "real_drive_command_samples": 220,
                        "imu_samples": 100,
                        "active_imu_samples": 80,
                        "coverage_state_samples": 400,
                        "coverage_forward_state_samples": 30,
                        "coverage_turn_state_samples": 350,
                        "coverage_terminal_mode": "done",
                        "coverage_terminal_reason": "distance_cap",
                        "coverage_terminal_fault": "",
                        "bounds": {"min_x_m": 0.0, "max_x_m": 0.15, "min_y_m": 0.0, "max_y_m": 0.15},
                    }
                ),
                encoding="utf-8",
            )

            report = promote_run_map_update_to_canonical(root / "run_spin", current)

            self.assertFalse(report.promoted)
            failures = str(report.validation["failures"])
            self.assertIn("net displacement/path ratio", failures)
            self.assertIn("trajectory bbox span", failures)
            self.assertIn("turn/forward state ratio", failures)

    def test_bootstraps_canonical_from_valid_run_update(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            current = root / "current"
            current.mkdir()
            Image.new("RGB", (4, 4), (172, 181, 188)).save(current / "map.png")
            (current / "map.json").write_text(
                '{"width_px": 4, "height_px": 4, "resolution_m": 0.05, "origin_x_m": 0.0, "origin_y_m": 0.0}',
                encoding="utf-8",
            )
            run_update = root / "run_d" / "map_update"
            run_update.mkdir(parents=True)
            Image.new("RGB", (3, 2), (242, 246, 248)).save(run_update / "run_map_update.png")
            (run_update / "run_map_update_report.json").write_text(
                json.dumps(
                    {
                        "used_scans": 10,
                        "free_cells": 6,
                        "occupied_cells": 0,
                        "resolution_m": 0.05,
                        "pose_frame_id": "odom",
                        "trajectory_length_m": 0.5,
                        "command_samples": 4,
                        "nonzero_command_samples": 4,
                        "real_drive_command_samples": 4,
                        "imu_samples": 12,
                        "active_imu_samples": 4,
                        "bounds": {"min_x_m": -1.0, "max_x_m": -0.85, "min_y_m": 2.0, "max_y_m": 2.10},
                    }
                ),
                encoding="utf-8",
            )

            report = bootstrap_canonical_from_run_map_update(
                root / "run_d",
                current,
                versions_dir=root / "versions",
                config=CanonicalUpdateConfig(
                    min_used_scans=1,
                    min_evidence_cells=1,
                    min_trajectory_length_m=0.1,
                    min_nonzero_command_samples=1,
                    min_real_drive_command_samples=1,
                    min_imu_samples=1,
                    min_active_imu_samples=1,
                ),
            )

            self.assertTrue(report.bootstrapped)
            metadata = json.loads((current / "map.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["frame_id"], "odom")
            self.assertEqual(metadata["source_type"], "ros_run_map_update")
            self.assertAlmostEqual(metadata["origin_x_m"], -1.0)
            self.assertAlmostEqual(metadata["origin_y_m"], 2.0)


def _write_valid_update_report(path: Path) -> None:
    path.write_text(
        json.dumps(
            {
                "used_scans": 10,
                "free_cells": 1,
                "occupied_cells": 1,
                "resolution_m": 0.05,
                "pose_frame_id": "odom",
                "trajectory_length_m": 0.5,
                "net_displacement_m": 0.5,
                "trajectory_bbox_width_m": 0.5,
                "trajectory_bbox_height_m": 0.1,
                "max_pose_jump_m": 0.01,
                "command_samples": 4,
                "nonzero_command_samples": 4,
                "real_drive_command_samples": 4,
                "imu_samples": 12,
                "active_imu_samples": 4,
                "coverage_state_samples": 4,
                "coverage_forward_state_samples": 4,
                "coverage_turn_state_samples": 0,
                "coverage_terminal_mode": "done",
                "coverage_terminal_reason": "distance_cap",
                "coverage_terminal_fault": "",
                "bounds": {"min_x_m": 0.0, "max_x_m": 0.15, "min_y_m": 0.0, "max_y_m": 0.05},
            }
        ),
        encoding="utf-8",
    )
