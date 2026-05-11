from __future__ import annotations

import base64
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from PIL import Image
from sn15_drive.four_inch_canalyst import FourInchDriveConfig
from sn15_mapping.map_annotations import MapPoint
from sn15_camera.streams import CameraFrame, ImuSample, time_ns
from sn15_navigation.controller import VelocityCommand
from sn15_navigation.occupancy_grid import GridCell, OCCUPIED, OccupancyGrid
from sn15_web.teleop_server import (
    LiveIsaacVslamPublisher,
    NavigationMissionManager,
    RosMapPoseBridge,
    TeleopDrive,
    TeleopSurveyRecorder,
    LiveMapPose,
    WebTeleopConfig,
    _restore_live_pose,
    _save_live_pose,
    _yaw_from_quaternion,
    list_generated_maps,
    list_run_map_updates,
    load_canonical_map,
    occupancy_grid_to_image,
    static_maneuver_report,
    build_vslam_diagnostics,
)


class TeleopDriveTests(unittest.TestCase):
    def test_dry_run_clamps_and_inverts_right_motor(self) -> None:
        drive = TeleopDrive(
            real_drive=False,
            arm_token="",
            drive_confirm="",
            max_linear_mps=0.05,
            max_angular_radps=0.12,
            watchdog_timeout_s=0.2,
            drive_config=FourInchDriveConfig(max_wheel_rpm=80),
        )
        drive.start()
        try:
            status = drive.command(5.0, 5.0, source="test")
        finally:
            drive.close()

        self.assertEqual(status["last_command"]["linear_mps"], 0.05)
        self.assertEqual(status["last_command"]["angular_radps"], 0.12)
        self.assertFalse(status["real_drive"])
        self.assertLessEqual(abs(status["journal_tail"][-1]["left_rpm"]), 80)
        self.assertLessEqual(abs(status["journal_tail"][-1]["right_rpm"]), 80)

    def test_drive_updates_live_pose_estimate_when_initialized(self) -> None:
        pose = LiveMapPose()
        pose.set_pose(1.0, 2.0)
        drive = TeleopDrive(
            real_drive=False,
            arm_token="",
            drive_confirm="",
            max_linear_mps=0.05,
            max_angular_radps=0.12,
            watchdog_timeout_s=0.2,
            drive_config=FourInchDriveConfig(max_wheel_rpm=80),
            live_pose=pose,
        )

        drive.command(0.05, 0.0, source="test")
        status = pose.status()

        self.assertTrue(status["available"])
        self.assertEqual(status["source"], "teleop_dead_reckoning")

    def test_zero_drive_command_preserves_manual_pose_source(self) -> None:
        pose = LiveMapPose()
        pose.set_pose(1.0, 2.0, source="manual_start_confirmed")
        drive = TeleopDrive(
            real_drive=False,
            arm_token="",
            drive_confirm="",
            max_linear_mps=0.05,
            max_angular_radps=0.12,
            watchdog_timeout_s=0.2,
            drive_config=FourInchDriveConfig(max_wheel_rpm=80),
            live_pose=pose,
        )

        drive.command(0.0, 0.0, source="test_zero")

        self.assertEqual(pose.status()["source"], "manual_start_confirmed")

    def test_real_drive_requires_existing_hardware_arm_contract(self) -> None:
        with self.assertRaises(ValueError):
            TeleopDrive(
                real_drive=True,
                arm_token="",
                drive_confirm="",
                max_linear_mps=0.05,
                max_angular_radps=0.12,
                watchdog_timeout_s=0.2,
            )


class MapImageTests(unittest.TestCase):
    def test_occupancy_grid_image_encodes_as_png(self) -> None:
        grid = OccupancyGrid(width=8, height=8, resolution_m=0.05)
        grid.set(GridCell(3, 4), 100)

        image = occupancy_grid_to_image(grid, size_px=64)

        self.assertEqual(image.size, (64, 64))
        encoded = base64.b64encode(image.tobytes())
        self.assertGreater(len(encoded), 0)


class TeleopSurveyRecorderTests(unittest.TestCase):
    def test_records_frames_imu_commands_and_manifest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TeleopSurveyRecorder(survey_root=Path(tmp))
            status = recorder.start(calibration_json="{}", capabilities={"mxid": "synthetic"})
            self.assertTrue(status["active"])
            output_dir = Path(status["output_dir"])

            timestamp = time_ns()
            recorder.observe(
                CameraFrame(
                    stream="rgb",
                    timestamp_ns=timestamp,
                    width=2,
                    height=1,
                    encoding="rgb8",
                    payload=bytes([0, 1, 2, 3, 4, 5]),
                    sequence=1,
                )
            )
            recorder.observe(ImuSample(timestamp_ns=timestamp, accel_mps2=(0.0, 0.0, 9.81), gyro_radps=(0.0, 0.0, 0.0), sequence=1))
            recorder.stop()

            self.assertTrue((output_dir / "manifest.json").exists())
            self.assertTrue((output_dir / "rgb" / "00000001.bin").exists())
            self.assertTrue((output_dir / "imu.jsonl").exists())


class NavigationMissionManagerTests(unittest.TestCase):
    def test_round_trip_plans_both_legs_but_blocks_without_autonomy_gates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            canonical_dir = root / "current"
            canonical_dir.mkdir()
            Image.new("RGB", (40, 30), (236, 239, 241)).save(canonical_dir / "map.png")
            (canonical_dir / "map.json").write_text(
                json.dumps(
                    {
                        "format": "sn15_canonical_occupancy_map_v1",
                        "source_survey": "test",
                        "image": "map.png",
                        "width_px": 40,
                        "height_px": 30,
                        "resolution_m": 0.1,
                        "origin_x_m": 0.0,
                        "origin_y_m": 0.0,
                    }
                ),
                encoding="utf-8",
            )
            survey = TeleopSurveyRecorder(root / "surveys")
            pose = LiveMapPose()
            pose.set_pose(0.2, 0.2, source="manual_estimate")
            manager = NavigationMissionManager(
                config=WebTeleopConfig(source="synthetic", canonical_map_dir=str(canonical_dir), survey_root=str(root / "surveys")),
                vision=SimpleNamespace(snapshot=lambda: {"status": {"running": True}, "projection": {"valid_depth_pixels": 10}}),
                drive=SimpleNamespace(real_drive=False),
                survey_recorder=survey,
                live_pose=pose,
            )

            result = manager.start_round_trip(home=MapPoint(0.2, 0.2), goal=MapPoint(2.0, 1.0), robot_radius_m=0.0, snap_radius_m=0.0)

            self.assertEqual(result["state"], "blocked")
            self.assertIn("outbound", result)
            self.assertIn("return", result)
            self.assertTrue(any("Isaac ROS map localization" in failure for failure in result["gate_failures"]))

    def test_pause_and_emergency_stop_force_zero_drive_command(self) -> None:
        drive = TeleopDrive(
            real_drive=False,
            arm_token="",
            drive_confirm="",
            max_linear_mps=0.05,
            max_angular_radps=0.12,
            watchdog_timeout_s=0.2,
            drive_config=FourInchDriveConfig(max_wheel_rpm=80),
        )
        manager = NavigationMissionManager(
            config=WebTeleopConfig(source="synthetic"),
            vision=SimpleNamespace(snapshot=lambda: {"status": {"running": True}, "projection": {"valid_depth_pixels": 10}}),
            drive=drive,
            survey_recorder=TeleopSurveyRecorder(Path(tempfile.mkdtemp())),
            live_pose=LiveMapPose(),
        )
        drive.command(0.05, 0.0, source="test")

        paused = manager.pause()
        stopped = manager.emergency_stop()

        self.assertEqual(paused["state"], "paused")
        self.assertEqual(stopped["state"], "emergency_stopped")
        self.assertEqual(drive.status()["last_command"]["linear_mps"], 0.0)

    def test_gate_failures_include_near_obstacle_and_vslam_stream_health(self) -> None:
        drive = SimpleNamespace(real_drive=True)
        survey = SimpleNamespace(status=lambda: {"active": False})
        pose = LiveMapPose()
        pose.set_pose(1.0, 2.0, source="isaac_ros_visual_slam_map")
        vslam = SimpleNamespace(
            enabled=True,
            status=lambda: {
                "started": True,
                "isaac_running": True,
                "stereo_age_s": 1.7,
                "stereo_rate_hz": 2.0,
                "max_recent_stereo_interval_s": 2.5,
            },
        )
        vision = SimpleNamespace(
            vslam_publisher=vslam,
            snapshot=lambda: {
                "status": {"running": True},
                "projection": {"valid_depth_pixels": 10, "nearest_obstacle_m": 0.5},
            },
        )
        manager = NavigationMissionManager(
            config=WebTeleopConfig(
                source="synthetic",
                real_drive=True,
                autonomous_navigation=True,
                navigation_confirm=NavigationMissionManager.REQUIRED_CONFIRM,
            ),
            vision=vision,
            drive=drive,
            survey_recorder=survey,
            live_pose=pose,
        )

        failures = manager._gate_failures()
        preflight = manager.preflight_status()

        self.assertTrue(any("autonomous start clearance" in failure for failure in failures))
        self.assertTrue(any("stereo stream is stale" in failure for failure in failures))
        self.assertTrue(any("stereo rate is too low" in failure for failure in failures))
        self.assertTrue(any("frame gap" in failure for failure in failures))
        self.assertFalse(preflight["ready"])
        self.assertEqual(preflight["gate_failures"], failures)

    def test_preflight_allows_forward_blocked_start_when_recovery_pivot_is_clear(self) -> None:
        grid = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        grid.set(grid.world_to_cell(SimpleNamespace(x=0.35, y=0.18)), OCCUPIED)
        drive = SimpleNamespace(real_drive=True)
        survey = SimpleNamespace(status=lambda: {"active": False})
        pose = LiveMapPose()
        pose.set_pose(1.0, 2.0, source="isaac_ros_visual_slam_map")
        pose.set_pose(1.0, 2.0, source="isaac_ros_visual_slam_map")
        vslam = SimpleNamespace(
            enabled=True,
            status=lambda: {
                "started": True,
                "isaac_running": True,
                "stereo_age_s": 0.1,
                "stereo_rate_hz": 8.0,
                "max_recent_stereo_interval_s": 0.1,
            },
        )
        vision = SimpleNamespace(
            vslam_publisher=vslam,
            snapshot=lambda: {
                "status": {"running": True},
                "projection": {"valid_depth_pixels": 100, "nearest_obstacle_m": 0.9},
                "grid": grid,
            },
        )
        manager = NavigationMissionManager(
            config=WebTeleopConfig(
                source="synthetic",
                real_drive=True,
                autonomous_navigation=True,
                navigation_confirm=NavigationMissionManager.REQUIRED_CONFIRM,
            ),
            vision=vision,
            drive=drive,
            survey_recorder=survey,
            live_pose=pose,
        )

        preflight = manager.preflight_status()

        self.assertTrue(preflight["ready"])
        self.assertEqual(preflight["gate_failures"], [])

    def test_navigation_safety_issue_detects_pose_jump(self) -> None:
        pose = LiveMapPose()
        pose.set_pose(0.0, 0.0, source="isaac_ros_visual_slam_map")
        pose.set_pose(2.0, 0.0, source="isaac_ros_visual_slam_map")
        vision = SimpleNamespace(
            vslam_publisher=SimpleNamespace(enabled=False),
            snapshot=lambda: {"status": {"running": True}, "projection": {"nearest_obstacle_m": 2.0}},
        )
        manager = NavigationMissionManager(
            config=WebTeleopConfig(source="synthetic"),
            vision=vision,
            drive=SimpleNamespace(real_drive=True),
            survey_recorder=SimpleNamespace(status=lambda: {"active": False}),
            live_pose=pose,
        )

        self.assertIn("pose jumped", manager._navigation_safety_issue())

    def test_local_recovery_uses_clear_pivot_and_resumes_after_recheck(self) -> None:
        blocked = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        blocked.set(blocked.world_to_cell(SimpleNamespace(x=0.35, y=0.18)), OCCUPIED)
        clear = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        snapshots_seen = {"count": 0}

        def snapshot() -> dict[str, object]:
            snapshots_seen["count"] += 1
            grid = blocked if snapshots_seen["count"] < 4 else clear
            return {
                "status": {"running": True},
                "projection": {"nearest_obstacle_m": 1.0, "occupied_cells": 1, "valid_depth_pixels": 100},
                "grid": grid,
            }

        class FakeDrive:
            real_drive = True
            max_angular_radps = 1.0

            def __init__(self) -> None:
                self.commands: list[tuple[float, float, str]] = []

            def command(self, linear: float, angular: float, source: str) -> dict[str, object]:
                self.commands.append((linear, angular, source))
                return {}

            def stop(self, *, reason: str = "operator_stop") -> dict[str, object]:
                self.commands.append((0.0, 0.0, reason))
                return {}

        pose = LiveMapPose()
        pose.set_pose(0.0, 0.0, 0.0, source="isaac_ros_visual_slam_map")
        pose.set_pose(0.0, 0.0, 0.0, source="isaac_ros_visual_slam_map")
        drive = FakeDrive()
        manager = NavigationMissionManager(
            config=WebTeleopConfig(
                source="synthetic",
                real_drive=True,
                autonomous_navigation=True,
                navigation_confirm=NavigationMissionManager.REQUIRED_CONFIRM,
            ),
            vision=SimpleNamespace(
                vslam_publisher=SimpleNamespace(
                    enabled=True,
                    status=lambda: {
                        "started": True,
                        "isaac_running": True,
                        "stereo_age_s": 0.1,
                        "stereo_rate_hz": 8.0,
                        "max_recent_stereo_interval_s": 0.1,
                    },
                ),
                snapshot=snapshot,
            ),
            drive=drive,
            survey_recorder=SimpleNamespace(status=lambda: {"active": False}),
            live_pose=pose,
        )

        recovered = manager._attempt_local_recovery(target=MapPoint(1.0, -1.0), attempt=0)

        self.assertTrue(recovered)
        self.assertTrue(recovered.recovered)
        self.assertTrue(any(linear == 0.0 and angular < 0.0 and source == "autonomous_recovery" for linear, angular, source in drive.commands))
        self.assertEqual(manager._navigation_safety_issue(), "")

    def test_autonomous_mission_owns_drive_until_finished_or_aborted(self) -> None:
        manager = NavigationMissionManager(
            config=WebTeleopConfig(source="synthetic"),
            vision=SimpleNamespace(snapshot=lambda: {"status": {"running": True}, "projection": {"valid_depth_pixels": 10}}),
            drive=SimpleNamespace(real_drive=True),
            survey_recorder=SimpleNamespace(status=lambda: {"active": False}),
            live_pose=LiveMapPose(),
        )

        self.assertTrue(manager.manual_drive_allowed())
        manager._set_mission_status("executing", "test mission")
        self.assertTrue(manager.owns_drive())
        self.assertFalse(manager.manual_drive_allowed())
        manager._set_mission_status("aborted", "test abort")
        self.assertFalse(manager.owns_drive())
        self.assertTrue(manager.manual_drive_allowed())

    def test_execute_round_trip_runs_recovery_before_aborting_forward_blocked_corridor(self) -> None:
        blocked = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        blocked.set(blocked.world_to_cell(SimpleNamespace(x=0.35, y=0.18)), OCCUPIED)
        clear = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        snapshots_seen = {"count": 0}

        def snapshot() -> dict[str, object]:
            snapshots_seen["count"] += 1
            grid = blocked if snapshots_seen["count"] < 4 else clear
            return {
                "status": {"running": True, "capabilities": {}},
                "projection": {"nearest_obstacle_m": 1.0, "occupied_cells": 1, "valid_depth_pixels": 100},
                "grid": grid,
            }

        class FakeDrive:
            real_drive = True
            max_linear_mps = 0.05
            max_angular_radps = 1.0

            def __init__(self) -> None:
                self.commands: list[tuple[float, float, str]] = []

            def command(self, linear: float, angular: float, source: str) -> dict[str, object]:
                self.commands.append((linear, angular, source))
                return {}

            def stop(self, *, reason: str = "operator_stop") -> dict[str, object]:
                self.commands.append((0.0, 0.0, reason))
                return {}

        class FakeSurvey:
            def __init__(self) -> None:
                self.active = False

            def start(self, *, calibration_json: str | None = None, capabilities: dict[str, object] | None = None) -> dict[str, object]:
                self.active = True
                return {"active": True}

            def stop(self) -> dict[str, object]:
                self.active = False
                return {"active": False}

            def status(self) -> dict[str, object]:
                return {"active": self.active}

        pose = LiveMapPose()
        pose.set_pose(0.0, 0.0, 0.0, source="isaac_ros_visual_slam_map")
        pose.set_pose(0.0, 0.0, 0.0, source="isaac_ros_visual_slam_map")
        drive = FakeDrive()
        manager = NavigationMissionManager(
            config=WebTeleopConfig(
                source="synthetic",
                real_drive=True,
                autonomous_navigation=True,
                navigation_confirm=NavigationMissionManager.REQUIRED_CONFIRM,
            ),
            vision=SimpleNamespace(
                _calibration_json=None,
                vslam_publisher=SimpleNamespace(
                    enabled=True,
                    status=lambda: {
                        "started": True,
                        "isaac_running": True,
                        "stereo_age_s": 0.1,
                        "stereo_rate_hz": 8.0,
                        "max_recent_stereo_interval_s": 0.1,
                    },
                ),
                snapshot=snapshot,
            ),
            drive=drive,
            survey_recorder=FakeSurvey(),
            live_pose=pose,
        )
        manager.RECOVERY_TURN_RAD = 0.01
        manager.RECOVERY_RECHECK_SETTLE_S = 0.0

        manager._execute_round_trip([MapPoint(0.09, -0.09)])

        status = manager.status()
        self.assertEqual(status["state"], "completed")
        self.assertNotEqual(status["message"], NavigationMissionManager.FORWARD_BLOCKED_MESSAGE)
        self.assertTrue(any(linear == 0.0 and angular < 0.0 and source == "autonomous_recovery" for linear, angular, source in drive.commands))


class StaticManeuverReportTests(unittest.TestCase):
    def test_detects_forward_and_turn_collision_risk_without_motion(self) -> None:
        grid = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        grid.set(grid.world_to_cell(SimpleNamespace(x=0.35, y=0.18)), OCCUPIED)

        report = static_maneuver_report(
            grid,
            projection={"nearest_obstacle_m": 0.35, "occupied_cells": 1, "valid_depth_pixels": 100},
            vslam={"stereo_rate_hz": 8.0, "max_recent_stereo_interval_s": 0.1},
        )

        self.assertFalse(report["ready"])
        self.assertFalse(report["movement_commanded"])
        self.assertFalse(report["checks"]["forward_clear"])
        self.assertFalse(report["checks"]["turn_in_place_clear"])
        self.assertIn("forward footprint corridor is blocked", report["issues"])

    def test_reports_clear_static_options(self) -> None:
        grid = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)

        report = static_maneuver_report(
            grid,
            projection={"nearest_obstacle_m": None, "occupied_cells": 0, "valid_depth_pixels": 100},
            vslam={"stereo_rate_hz": 8.0, "max_recent_stereo_interval_s": 0.1},
        )

        self.assertTrue(report["ready"])
        self.assertIn("forward", report["safe_options"])
        self.assertIn("turn_in_place", report["safe_options"])


class LiveMapPosePersistenceTests(unittest.TestCase):
    def test_localized_pose_source_survives_drive_command(self) -> None:
        pose = LiveMapPose()
        pose.set_pose(1.0, 2.0, 0.0, source="isaac_ros_visual_slam_map")

        pose.update_command(VelocityCommand(0.05, 0.0), source="autonomous_round_trip")
        status = pose.status()

        self.assertEqual(status["source"], "isaac_ros_visual_slam_map")
        self.assertEqual(status["note"], "online Isaac ROS map-frame pose")

    def test_manual_pose_source_uses_dead_reckoning_for_motion_command(self) -> None:
        pose = LiveMapPose()
        pose.set_pose(1.0, 2.0, 0.0, source="manual_estimate")

        pose.update_command(VelocityCommand(0.05, 0.0), source="teleop_dead_reckoning")
        status = pose.status()

        self.assertEqual(status["source"], "teleop_dead_reckoning")
        self.assertFalse(status["stale"])

    def test_persists_and_restores_live_map_pose(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            canonical_dir = Path(tmp)
            pose = LiveMapPose()
            status = pose.set_pose(1.5, 2.5, 0.25, source="manual_estimate")

            _save_live_pose(canonical_dir, status)
            restored = LiveMapPose()
            _restore_live_pose(restored, canonical_dir)
            restored_status = restored.status()

            self.assertTrue(restored_status["available"])
            self.assertAlmostEqual(restored_status["x_m"], 1.5)
            self.assertAlmostEqual(restored_status["y_m"], 2.5)
            self.assertAlmostEqual(restored_status["yaw_rad"], 0.25)


class RosMapPoseBridgeTests(unittest.TestCase):
    def test_disabled_bridge_reports_not_running(self) -> None:
        bridge = RosMapPoseBridge(
            live_pose=LiveMapPose(),
            enabled=False,
            map_frame="map",
            base_frame="base_link",
            odometry_topic="/visual_slam/tracking/odometry",
        )

        bridge.start()
        status = bridge.status()

        self.assertFalse(status["enabled"])
        self.assertFalse(status["running"])

    def test_yaw_from_quaternion(self) -> None:
        self.assertAlmostEqual(_yaw_from_quaternion(0.0, 0.0, 0.0, 1.0), 0.0)


class LiveIsaacVslamPublisherTests(unittest.TestCase):
    def test_ros_stamp_helper_is_strictly_monotonic(self) -> None:
        publisher = LiveIsaacVslamPublisher(enabled=True)

        first = publisher._next_ros_stamp_ns_locked()
        publisher._last_ros_stamp_ns = 10**30
        second = publisher._next_ros_stamp_ns_locked()

        self.assertGreater(second, 10**30)
        self.assertGreater(second, first)

    def test_disabled_publisher_ignores_observations(self) -> None:
        publisher = LiveIsaacVslamPublisher(enabled=False)

        publisher.observe(
            CameraFrame(
                stream="left",
                timestamp_ns=time_ns(),
                width=2,
                height=1,
                encoding="mono8",
                payload=b"\x00\x01",
            ),
            calibration_json=None,
        )

        self.assertFalse(publisher.status()["started"])

    def test_vslam_diagnostics_blocks_dimension_mismatch_and_weak_pose(self) -> None:
        diagnostics = build_vslam_diagnostics(
            vslam={
                "stereo_rate_hz": 5.0,
                "stereo_age_s": 0.2,
                "log_diagnostics": {"dimension_mismatch_errors": 1},
            },
            pose={
                "available": True,
                "stale": False,
                "source": "isaac_ros_visual_slam_map",
                "age_s": 0.2,
                "observation_rate_hz": 0.5,
                "last_observation_delta_m": 0.0,
                "last_observation_yaw_delta_rad": 0.0,
            },
            ros_pose_bridge={"odometry_anchor": "map->base_link"},
            vision={"status": {"running": True}},
        )

        self.assertFalse(diagnostics["ready"])
        self.assertTrue(any("dimension mismatch" in failure for failure in diagnostics["gate_failures"]))
        self.assertTrue(any("pose update rate" in failure for failure in diagnostics["gate_failures"]))

    def test_vslam_diagnostics_allows_fresh_localized_pose(self) -> None:
        diagnostics = build_vslam_diagnostics(
            vslam={"stereo_rate_hz": 5.0, "stereo_age_s": 0.2, "log_diagnostics": {}},
            pose={
                "available": True,
                "stale": False,
                "source": "isaac_ros_visual_slam_map",
                "age_s": 0.2,
                "observation_rate_hz": 6.0,
                "last_observation_delta_m": 0.01,
                "last_observation_yaw_delta_rad": 0.01,
            },
            ros_pose_bridge={"odometry_anchor": "map->base_link"},
            vision={"status": {"running": True}},
        )

        self.assertTrue(diagnostics["ready"])

    def test_vslam_diagnostics_does_not_invent_stale_age_when_age_missing(self) -> None:
        diagnostics = build_vslam_diagnostics(
            vslam={"stereo_rate_hz": 5.0, "stereo_age_s": 0.2, "log_diagnostics": {}},
            pose={
                "available": True,
                "stale": False,
                "source": "isaac_ros_visual_slam_map",
                "observation_rate_hz": 6.0,
                "last_observation_delta_m": 0.0,
                "last_observation_yaw_delta_rad": 0.0,
            },
            ros_pose_bridge={"odometry_anchor": "map->base_link"},
            vision={"status": {"running": True}},
        )

        self.assertTrue(diagnostics["ready"])
        self.assertIsNone(diagnostics["metrics"]["pose_age_s"])

    def test_vslam_diagnostics_tolerates_brief_stereo_age_when_pose_is_fresh(self) -> None:
        diagnostics = build_vslam_diagnostics(
            vslam={"stereo_rate_hz": 8.0, "stereo_age_s": 1.01, "log_diagnostics": {}},
            pose={
                "available": True,
                "stale": False,
                "source": "isaac_ros_visual_slam_map",
                "age_s": 0.03,
                "observation_rate_hz": 45.0,
                "last_observation_delta_m": 0.0,
                "last_observation_yaw_delta_rad": 0.0,
            },
            ros_pose_bridge={"odometry_anchor": "map->base_link"},
            vision={"status": {"running": True}},
        )

        self.assertTrue(diagnostics["ready"])
        self.assertEqual(diagnostics["gate_failures"], [])

    def test_vslam_diagnostics_blocks_hard_stale_stereo_even_with_fresh_pose(self) -> None:
        diagnostics = build_vslam_diagnostics(
            vslam={"stereo_rate_hz": 8.0, "stereo_age_s": 3.5, "log_diagnostics": {}},
            pose={
                "available": True,
                "stale": False,
                "source": "isaac_ros_visual_slam_map",
                "age_s": 0.03,
                "observation_rate_hz": 45.0,
                "last_observation_delta_m": 0.0,
                "last_observation_yaw_delta_rad": 0.0,
            },
            ros_pose_bridge={"odometry_anchor": "map->base_link"},
            vision={"status": {"running": True}},
        )

        self.assertFalse(diagnostics["ready"])
        self.assertTrue(any("hard-stale" in failure for failure in diagnostics["gate_failures"]))


class GeneratedMapsTests(unittest.TestCase):
    def test_lists_generated_floor_maps(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            survey = root / "survey_test"
            map_dir = survey / "floor_map"
            map_dir.mkdir(parents=True)
            (map_dir / "floor_map.png").write_bytes(b"png")
            (map_dir / "floor_map_report.json").write_text('{"processed_depth_frames": 3, "occupied_points": 4}', encoding="utf-8")
            (survey / "manifest.json").write_text('{"duration_s": 5.0, "frame_counts": {"rgb": 2}}', encoding="utf-8")

            maps = list_generated_maps(root)

            self.assertEqual(len(maps), 1)
            self.assertEqual(maps[0]["survey_name"], "survey_test")
            self.assertEqual(maps[0]["processed_depth_frames"], 3)
            self.assertEqual(maps[0]["duration_s"], 5.0)
            self.assertEqual(maps[0]["map_kind"], "floor_map")

    def test_lists_run_map_updates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run = root / "run_test"
            map_dir = run / "map_update"
            map_dir.mkdir(parents=True)
            (map_dir / "run_map_update.png").write_bytes(b"png")
            (map_dir / "run_map_update_report.json").write_text(
                '{"used_scans": 7, "free_cells": 11, "occupied_cells": 5, "width_px": 20, "height_px": 10}',
                encoding="utf-8",
            )

            maps = list_run_map_updates(root)

            self.assertEqual(len(maps), 1)
            self.assertEqual(maps[0]["survey_name"], "run_test")
            self.assertEqual(maps[0]["map_kind"], "run_update")
            self.assertEqual(maps[0]["used_scans"], 7)
            self.assertEqual(maps[0]["occupied_cells"], 5)

    def test_loads_canonical_map_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            current = Path(tmp)
            (current / "map.json").write_text('{"source_survey": "survey_test", "width_px": 3}', encoding="utf-8")

            payload = load_canonical_map(current)

            self.assertTrue(payload["available"])
            self.assertEqual(payload["metadata"]["source_survey"], "survey_test")


if __name__ == "__main__":
    unittest.main()
