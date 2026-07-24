from __future__ import annotations

import base64
import json
import os
import signal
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
    PatrolPointsManager,
    PatrolServiceManager,
    RobotStackManager,
    RosMapPoseBridge,
    TeleopDrive,
    TeleopSurveyRecorder,
    LiveMapPose,
    WebTeleopConfig,
    _restore_live_pose,
    _save_live_pose,
    _yaw_from_quaternion,
    load_canonical_map,
    occupancy_grid_to_image,
    static_maneuver_report,
    build_vslam_diagnostics,
)


TOPIC_INFO_WITH_SUBSCRIBER = "Type: std_msgs/msg/String\nSubscription count: 1\n"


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
        manager.RECOVERY_OBSTACLE_WAIT_S = 0.0

        recovered = manager._attempt_local_recovery(target=MapPoint(1.0, -1.0), attempt=0)

        self.assertTrue(recovered)
        self.assertTrue(recovered.recovered)
        self.assertTrue(any(linear == 0.0 and angular < 0.0 and source == "autonomous_recovery" for linear, angular, source in drive.commands))
        self.assertEqual(manager._navigation_safety_issue(), "")

    def test_local_recovery_waits_for_sudden_obstacle_to_clear_before_pivot(self) -> None:
        blocked = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        blocked.set(blocked.world_to_cell(SimpleNamespace(x=0.35, y=0.18)), OCCUPIED)
        clear = OccupancyGrid(width=80, height=80, resolution_m=0.05, origin_x_m=0.0, origin_y_m=-2.0)
        snapshots_seen = {"count": 0}

        def snapshot() -> dict[str, object]:
            snapshots_seen["count"] += 1
            return {
                "status": {"running": True},
                "projection": {"nearest_obstacle_m": 1.0, "occupied_cells": 1, "valid_depth_pixels": 100},
                "grid": blocked if snapshots_seen["count"] < 3 else clear,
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
        manager.RECOVERY_OBSTACLE_WAIT_S = 0.05
        manager.RECOVERY_WAIT_POLL_S = 0.001

        recovered = manager._attempt_local_recovery(target=MapPoint(1.0, -1.0), attempt=0)

        self.assertTrue(recovered.recovered)
        self.assertEqual(recovered.attempts, 0)
        self.assertTrue(any(source == "navigation_obstacle_wait" for _, _, source in drive.commands))
        self.assertFalse(any(source == "autonomous_recovery" for _, _, source in drive.commands))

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
        manager.RECOVERY_OBSTACLE_WAIT_S = 0.0
        manager.RECOVERY_RECHECK_SETTLE_S = 0.0

        manager._execute_round_trip([MapPoint(0.09, -0.09)])

        status = manager.status()
        self.assertEqual(status["state"], "completed")
        self.assertNotEqual(status["message"], NavigationMissionManager.FORWARD_BLOCKED_MESSAGE)
        self.assertTrue(any(linear == 0.0 and angular < 0.0 and source == "autonomous_recovery" for linear, angular, source in drive.commands))


class PatrolServiceManagerTests(unittest.TestCase):
    def test_service_mode_publishes_selected_tables(self) -> None:
        calls: list[list[str]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:3] == ["ros2", "node", "info"]:
                return SimpleNamespace(returncode=0, stdout="/sn15_patrol_mission/go_to\n", stderr="")
            calls.append(args)
            return SimpleNamespace(returncode=0, stdout="published\n", stderr="")

        manager = PatrolServiceManager(command_runner=runner)

        result = manager.service_mode("mode2", ["table1", "t3"])

        self.assertEqual(result["state"], "active")
        self.assertEqual(json.loads(calls[-1][-1]), {"data": "mode2:t1,t3"})

    def test_service_mode_reports_publish_failure_when_ros_pub_fails(self) -> None:
        calls: list[list[str]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            calls.append(args)
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        manager = PatrolServiceManager(command_runner=runner)

        result = manager.service_mode("mode1", ["t1"])

        self.assertEqual(result["state"], "error")
        self.assertEqual(result["message"], "node not found")
        self.assertEqual([call[:3] for call in calls], [["ros2", "topic", "pub"]])

    def test_status_includes_latest_patrol_mission_state_when_available(self) -> None:
        mission_state = {
            "state": "waiting_at_waypoint",
            "waypoint": {"name": "t1"},
            "wait_s": 30.0,
            "wait_remaining_s": 18.5,
        }

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:3] == ["ros2", "topic", "info"]:
                return SimpleNamespace(returncode=0, stdout=TOPIC_INFO_WITH_SUBSCRIBER, stderr="")
            if args[:3] == ["ros2", "topic", "echo"]:
                return SimpleNamespace(returncode=0, stdout=json.dumps(mission_state) + "\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="unexpected command")

        manager = PatrolServiceManager(command_runner=runner)

        status = manager.status(check_graph=True)

        self.assertTrue(status["mission_state_available"])
        self.assertEqual(status["mission_state"]["state"], "waiting_at_waypoint")
        self.assertEqual(status["mission_state"]["wait_remaining_s"], 18.5)

    def test_status_uses_idle_when_latest_mission_is_inactive(self) -> None:
        mission_state = {
            "active": False,
            "state": "idle",
            "current_waypoint": {"name": "t3"},
        }

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:3] == ["ros2", "topic", "pub"]:
                return SimpleNamespace(returncode=0, stdout="published\n", stderr="")
            if args[:3] == ["ros2", "topic", "info"]:
                return SimpleNamespace(returncode=0, stdout=TOPIC_INFO_WITH_SUBSCRIBER, stderr="")
            if args[:3] == ["ros2", "topic", "echo"]:
                return SimpleNamespace(returncode=0, stdout=json.dumps(mission_state) + "\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="unexpected command")

        manager = PatrolServiceManager(command_runner=runner)
        manager.stop()

        status = manager.status(check_graph=True)

        self.assertEqual(status["state"], "idle")
        self.assertEqual(status["message"], "mission state: idle")
        self.assertEqual(status["last_command"], "stop")
        self.assertTrue(status["mission_state_available"])

    def test_reset_status_clears_stale_active_command(self) -> None:
        manager = PatrolServiceManager(command_runner=lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout="published\n", stderr=""))

        manager.service_mode("mode3", ["t3"])
        status = manager.reset_status("robot stack was killed from the dashboard")

        self.assertEqual(status["state"], "idle")
        self.assertEqual(status["message"], "robot stack was killed from the dashboard")
        self.assertEqual(status["last_command"], "")
        self.assertEqual(status["last_flow"], "")

    def test_single_table_modes_reject_multiple_tables(self) -> None:
        manager = PatrolServiceManager(command_runner=lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout="", stderr=""))

        with self.assertRaises(ValueError):
            manager.service_mode("mode1", ["table1", "table2"])

    def test_service_mode_rejects_disabled_table_points(self) -> None:
        manager = PatrolServiceManager(
            command_runner=lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout="", stderr=""),
            enabled_tables_provider=lambda: ("t1", "t2"),
        )

        with self.assertRaisesRegex(ValueError, "not enabled: t3"):
            manager.service_mode("mode2", ["t1", "t3"])

    def test_direct_table_command_rejects_disabled_table_points(self) -> None:
        manager = PatrolServiceManager(
            command_runner=lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout="", stderr=""),
            enabled_tables_provider=lambda: ("t1",),
        )

        with self.assertRaisesRegex(ValueError, "not enabled: t2"):
            manager.publish("t2", flow="service_table")

    def test_cancel_service_resume_patrol_publishes_stop_then_patrol(self) -> None:
        commands: list[str] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            commands.append(json.loads(args[-1])["data"])
            return SimpleNamespace(returncode=0, stdout="published\n", stderr="")

        manager = PatrolServiceManager(command_runner=runner)

        result = manager.cancel_service_resume_patrol()

        self.assertEqual(result["state"], "active")
        self.assertEqual(commands, ["stop", "patrol"])


class PatrolPointsManagerTests(unittest.TestCase):
    def test_save_writes_contiguous_t_points(self) -> None:
        root = Path(tempfile.mkdtemp())
        points_path = root / "service_points.txt"
        manager = PatrolPointsManager(root_dir=root, points_path=points_path)

        result = manager.save(
            {
                "points": [
                    {"name": "kitchen", "x_m": 1.0, "y_m": 2.0, "yaw_rad": 0.0},
                    {"name": "counter", "x_m": 3.0, "y_m": 4.0, "yaw_rad": 1.0},
                    {"name": "t1", "enabled": True, "x_m": 5.0, "y_m": 6.0, "yaw_rad": 0.5},
                    {"name": "t2", "enabled": True, "x_m": 7.0, "y_m": 8.0, "yaw_rad": 0.0},
                ]
            }
        )

        self.assertTrue(result["saved"])
        text = points_path.read_text(encoding="utf-8")
        self.assertIn("t1 5.000 6.000 0.500000", text)
        self.assertIn("t2 7.000 8.000 0.000000", text)
        self.assertNotIn("table1", text)

    def test_save_rejects_table_gap(self) -> None:
        root = Path(tempfile.mkdtemp())
        manager = PatrolPointsManager(root_dir=root, points_path=root / "service_points.txt")

        with self.assertRaisesRegex(ValueError, "missing: t2"):
            manager.save(
                {
                    "points": [
                        {"name": "kitchen", "x_m": 1.0, "y_m": 2.0},
                        {"name": "counter", "x_m": 3.0, "y_m": 4.0},
                        {"name": "t1", "enabled": True, "x_m": 5.0, "y_m": 6.0},
                        {"name": "t3", "enabled": True, "x_m": 7.0, "y_m": 8.0},
                    ]
                }
            )


class RobotStackManagerTests(unittest.TestCase):
    def test_start_does_not_launch_duplicate_when_patrol_topic_is_visible(self) -> None:
        starts: list[list[str]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            return SimpleNamespace(returncode=0, stdout=TOPIC_INFO_WITH_SUBSCRIBER, stderr="")

        manager = RobotStackManager(
            root_dir=Path(tempfile.mkdtemp()),
            command_runner=runner,
            process_starter=lambda args, **kwargs: starts.append(args),
        )

        result = manager.start()

        self.assertEqual(result["state"], "running")
        self.assertEqual(starts, [])

    def test_start_launches_script_when_patrol_topic_is_missing(self) -> None:
        root = Path(tempfile.mkdtemp())
        script = root / "launch_stack"
        script.write_text("#!/usr/bin/env bash\n", encoding="utf-8")
        starts: list[list[str]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        class FakeProcess:
            returncode = None

            def poll(self) -> None:
                return None

        def starter(args: list[str], **_: object) -> FakeProcess:
            starts.append(args)
            return FakeProcess()

        manager = RobotStackManager(root_dir=root, launch_script=script, command_runner=runner, process_starter=starter)

        result = manager.start()

        self.assertEqual(result["state"], "starting")
        self.assertEqual(starts, [[str(script)]])
        self.assertTrue(Path(result["log_path"]).exists())

    def test_status_reports_canalyst_failure_from_launch_log(self) -> None:
        root = Path(tempfile.mkdtemp())
        script = root / "launch_stack"
        script.write_text("#!/usr/bin/env bash\n", encoding="utf-8")

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        class FakeProcess:
            returncode = 1

            def poll(self) -> int:
                return 1

        manager = RobotStackManager(root_dir=root, launch_script=script, command_runner=runner, process_starter=lambda args, **kwargs: FakeProcess())

        started = manager.start()
        Path(started["log_path"]).write_text(
            "[sn15_drive_bridge-15] sn15_drive_bridge startup/runtime failed: No Canalyst-II USB device found\n",
            encoding="utf-8",
        )

        status = manager.status()

        self.assertEqual(status["state"], "error")
        self.assertIn("CANalyst-II USB adapter is not detected", status["message"])
        self.assertEqual(status["log_path"], started["log_path"])

    def test_status_reports_canalyst_failure_when_launch_process_is_gone(self) -> None:
        root = Path(tempfile.mkdtemp())
        script = root / "launch_stack"
        script.write_text("#!/usr/bin/env bash\n", encoding="utf-8")

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=1, stdout="", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        class FakeProcess:
            returncode = None

            def poll(self) -> None:
                return None

        manager = RobotStackManager(root_dir=root, launch_script=script, command_runner=runner, process_starter=lambda args, **kwargs: FakeProcess())

        started = manager.start()
        Path(started["log_path"]).write_text("ValueError: No Canalyst-II USB device found\n", encoding="utf-8")

        status = manager.status(check_graph=True)

        self.assertEqual(status["state"], "error")
        self.assertIn("CANalyst-II USB adapter is not detected", status["message"])

    def test_status_ignores_old_failure_log_after_dashboard_restart_when_stack_is_idle(self) -> None:
        root = Path(tempfile.mkdtemp())
        log_dir = root / "data" / "runs" / "ros_logs"
        log_dir.mkdir(parents=True)
        log_path = log_dir / "service_robot_stack_123.log"
        log_path.write_text("ValueError: No Canalyst-II USB device found\n", encoding="utf-8")

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=1, stdout="", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        manager = RobotStackManager(root_dir=root, command_runner=runner)

        status = manager.status(check_graph=True)

        self.assertEqual(status["state"], "idle")
        self.assertEqual(status["message"], "robot stack has not been launched from the dashboard")
        self.assertEqual(status["log_path"], "")

    def test_status_summarizes_missing_motor_feedback_failure(self) -> None:
        root = Path(tempfile.mkdtemp())
        script = root / "launch_stack"
        script.write_text("#!/usr/bin/env bash\n", encoding="utf-8")
        log_dir = root / "data" / "runs" / "ros_logs"
        log_dir.mkdir(parents=True)

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=1, stdout="", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        class FakeProcess:
            returncode = None

            def poll(self) -> None:
                return None

        manager = RobotStackManager(root_dir=root, launch_script=script, command_runner=runner, process_starter=lambda args, **kwargs: FakeProcess())
        started = manager.start()
        Path(started["log_path"]).write_text("RuntimeError: start did not receive motor controller feedback on CAN ID 0x601\n", encoding="utf-8")

        status = manager.status(check_graph=True)

        self.assertEqual(status["state"], "error")
        self.assertIn("did not receive motor controller feedback", status["message"])
        self.assertIn("CAN-H/CAN-L", status["message"])

    def test_status_detects_running_stack_nodes_after_dashboard_restart(self) -> None:
        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=1, stdout="", stderr="")
            if args[:3] == ["ros2", "node", "list"]:
                return SimpleNamespace(
                    returncode=0,
                    stdout="/sn15_patrol_mission\n/sn15_drive_bridge\n/controller_server\n/planner_server\n/bt_navigator\n",
                    stderr="",
                )
            return SimpleNamespace(returncode=1, stdout="", stderr="unexpected command")

        manager = RobotStackManager(root_dir=Path(tempfile.mkdtemp()), command_runner=runner)

        status = manager.status(check_graph=True)

        self.assertEqual(status["state"], "running")
        self.assertEqual(status["message"], "robot navigation stack is already running")
        self.assertTrue(status["stack_nodes_available"])
        self.assertTrue(status["patrol_topic_available"])

    def test_graph_checked_running_state_persists_for_dashboard_status(self) -> None:
        root = Path(tempfile.mkdtemp())
        script = root / "launch_stack"
        script.write_text("#!/usr/bin/env bash\n", encoding="utf-8")

        class FakeProcess:
            returncode = None

            def poll(self) -> None:
                return None

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=0, stdout="1234\n", stderr="")
            if args[:3] == ["ros2", "topic", "info"]:
                return SimpleNamespace(returncode=0, stdout=TOPIC_INFO_WITH_SUBSCRIBER, stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="unexpected command")

        manager = RobotStackManager(root_dir=root, launch_script=script, command_runner=runner, process_starter=lambda args, **kwargs: FakeProcess())
        manager.start()

        graph_status = manager.status(check_graph=True)
        dashboard_status = manager.status()

        self.assertEqual(graph_status["state"], "running")
        self.assertEqual(dashboard_status["state"], "running")
        self.assertEqual(dashboard_status["message"], "robot navigation stack is running")

    def test_start_does_not_launch_duplicate_when_launch_process_exists(self) -> None:
        root = Path(tempfile.mkdtemp())
        script = root / "launch_stack"
        script.write_text("#!/usr/bin/env bash\n", encoding="utf-8")
        starts: list[list[str]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=0, stdout="123\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        manager = RobotStackManager(
            root_dir=root,
            launch_script=script,
            command_runner=runner,
            process_starter=lambda args, **kwargs: starts.append(args),
        )

        result = manager.start()

        self.assertEqual(result["state"], "running")
        self.assertEqual(starts, [])

    def test_kill_terminates_detected_launch_process_group(self) -> None:
        killed: list[tuple[int, int]] = []
        live = {"value": True}

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if live["value"] and args[:2] == ["pgrep", "-f"]:
                return SimpleNamespace(returncode=0, stdout="1234\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="node not found")

        manager = RobotStackManager(
            root_dir=Path(tempfile.mkdtemp()),
            command_runner=runner,
            process_killer=lambda pgid, sig: killed.append((pgid, sig)),
            process_group_getter=lambda pid: 9000 + pid,
            sleep_fn=lambda _: live.update(value=False),
        )

        result = manager.kill()

        self.assertEqual(result["state"], "idle")
        self.assertEqual(result["killed_process_groups"], [10234])
        self.assertEqual(result["forced_process_groups"], [])
        self.assertEqual(killed, [(10234, signal.SIGTERM)])

    def test_kill_terminates_orphaned_stack_node_processes(self) -> None:
        killed: list[tuple[int, int]] = []
        live = {"value": True}

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if live["value"] and args[:2] == ["pgrep", "-f"] and args[2] == "sn15_drive_bridge":
                return SimpleNamespace(returncode=0, stdout="2222\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="")

        manager = RobotStackManager(
            root_dir=Path(tempfile.mkdtemp()),
            command_runner=runner,
            process_killer=lambda pgid, sig: killed.append((pgid, sig)),
            process_group_getter=lambda pid: 7000 + pid,
            sleep_fn=lambda _: live.update(value=False),
        )

        result = manager.kill()

        self.assertEqual(result["state"], "idle")
        self.assertEqual(result["log_path"], "")
        self.assertEqual(result["killed_process_groups"], [9222])
        self.assertEqual(result["forced_process_groups"], [])
        self.assertEqual(killed, [(9222, signal.SIGTERM)])

    def test_kill_forces_stack_process_group_when_sigterm_does_not_clear_it(self) -> None:
        killed: list[tuple[int, int]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"] and args[2] == "sn15_drive_bridge":
                return SimpleNamespace(returncode=0, stdout="2222\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="")

        manager = RobotStackManager(
            root_dir=Path(tempfile.mkdtemp()),
            command_runner=runner,
            process_killer=lambda pgid, sig: killed.append((pgid, sig)),
            process_group_getter=lambda pid: 7000 + pid,
            sleep_fn=lambda _: None,
        )

        result = manager.kill()

        self.assertEqual(result["state"], "idle")
        self.assertEqual(result["killed_process_groups"], [9222])
        self.assertEqual(result["forced_process_groups"], [9222])
        self.assertEqual(killed, [(9222, signal.SIGTERM), (9222, signal.SIGKILL)])

    def test_kill_does_not_terminate_dashboard_process_group(self) -> None:
        own_pgid = os.getpgid(os.getpid())
        killed: list[tuple[int, int]] = []

        def runner(args: list[str], **_: object) -> SimpleNamespace:
            if args[:2] == ["pgrep", "-f"] and args[2] == "sn15_drive_bridge":
                return SimpleNamespace(returncode=0, stdout="2222\n", stderr="")
            return SimpleNamespace(returncode=1, stdout="", stderr="")

        manager = RobotStackManager(
            root_dir=Path(tempfile.mkdtemp()),
            command_runner=runner,
            process_killer=lambda pgid, sig: killed.append((pgid, sig)),
            process_group_getter=lambda pid: own_pgid,
        )

        result = manager.kill()

        self.assertEqual(result["state"], "idle")
        self.assertEqual(result["killed_process_groups"], [])
        self.assertEqual(result["forced_process_groups"], [])
        self.assertEqual(killed, [])

    def test_kill_reports_idle_when_stack_is_not_running(self) -> None:
        def runner(args: list[str], **_: object) -> SimpleNamespace:
            return SimpleNamespace(returncode=1, stdout="", stderr="")

        manager = RobotStackManager(root_dir=Path(tempfile.mkdtemp()), command_runner=runner)

        result = manager.kill()

        self.assertEqual(result["state"], "idle")
        self.assertEqual(result["log_path"], "")
        self.assertEqual(result["killed_process_groups"], [])
        self.assertEqual(result["forced_process_groups"], [])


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


class StaticMapTests(unittest.TestCase):
    def test_loads_canonical_map_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            current = Path(tmp)
            (current / "map.json").write_text('{"source_survey": "survey_test", "width_px": 3}', encoding="utf-8")

            payload = load_canonical_map(current)

            self.assertTrue(payload["available"])
            self.assertEqual(payload["metadata"]["source_survey"], "survey_test")

    def test_loads_ros_static_map_yaml_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            Image.new("L", (4, 3), 255).save(root / "floor.pgm")
            yaml_path = root / "floor.yaml"
            yaml_path.write_text(
                "image: floor.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
                encoding="utf-8",
            )

            payload = load_canonical_map(yaml_path)

            self.assertTrue(payload["available"])
            self.assertEqual(payload["metadata"]["source_survey"], "floor")
            self.assertEqual(payload["metadata"]["width_px"], 4)
            self.assertEqual(payload["metadata"]["origin_x_m"], -1.0)


if __name__ == "__main__":
    unittest.main()
