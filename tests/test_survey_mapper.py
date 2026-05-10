from __future__ import annotations

import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_mapping.survey_mapper import (
    Pose2D,
    TeleopCommandSample,
    build_floor_map,
    integrate_teleop_trajectory,
    render_navigation_map,
)
from sn15_navigation.geometry import Point2D
from sn15_vslam.backends import BackendQualityGate
from tests.test_vslam_backends import _write_stereo_dataset


class SurveyMapperTests(TestCase):
    def test_integrates_forward_motion(self) -> None:
        poses = integrate_teleop_trajectory(
            [TeleopCommandSample(timestamp_s=0.0, linear_mps=0.1, angular_radps=0.0)],
            [0.0, 1.0, 2.0],
        )

        self.assertAlmostEqual(poses[-1].x_m, 0.2, places=6)
        self.assertAlmostEqual(poses[-1].y_m, 0.0, places=6)

    def test_integrates_turning_motion(self) -> None:
        poses = integrate_teleop_trajectory(
            [TeleopCommandSample(timestamp_s=0.0, linear_mps=0.0, angular_radps=0.5)],
            [0.0, 2.0],
        )

        self.assertAlmostEqual(poses[-1].yaw_rad, 1.0, places=6)

    def test_build_floor_map_requires_isaac_vslam_pose(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            _write_stereo_dataset(dataset_dir)

            with self.assertRaisesRegex(RuntimeError, "Isaac ROS Visual SLAM pose is required"):
                build_floor_map(dataset_dir, dataset_dir / "floor_map", max_frames=1)

    def test_build_floor_map_uses_configured_isaac_vslam_pose(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            _write_stereo_dataset(dataset_dir)
            runner = Path(tmpdir) / "fake_isaac_runner.py"
            runner.write_text(
                "import json, os, pathlib\n"
                "out = pathlib.Path(os.environ['SN15_VSLAM_OUTPUT'])\n"
                "poses = [\n"
                " {'timestamp_s': 1.0, 'x_m': 0.0, 'y_m': 0.0, 'yaw_rad': 0.0, 'quality': 'tracked'},\n"
                " {'timestamp_s': 2.0, 'x_m': 0.2, 'y_m': 0.0, 'yaw_rad': 0.0, 'quality': 'tracked'},\n"
                " {'timestamp_s': 3.0, 'x_m': 0.0, 'y_m': 0.0, 'yaw_rad': 0.0, 'quality': 'tracked'}]\n"
                "(out / 'vslam_trajectory.json').write_text(json.dumps(poses))\n",
                encoding="utf-8",
            )
            previous = os.environ.get("SN15_ISAAC_VSLAM_COMMAND")
            os.environ["SN15_ISAAC_VSLAM_COMMAND"] = f"{os.sys.executable} {runner}"
            try:
                report = build_floor_map(
                    dataset_dir,
                    dataset_dir / "floor_map",
                    max_frames=2,
                    pose_quality_gate=BackendQualityGate(
                        min_successful_steps=1,
                        min_avg_inliers=0.0,
                        min_trajectory_length_m=0.1,
                        max_loop_error_m=1.0,
                        max_loop_error_ratio=1.0,
                    ),
                )
            finally:
                if previous is None:
                    os.environ.pop("SN15_ISAAC_VSLAM_COMMAND", None)
                else:
                    os.environ["SN15_ISAAC_VSLAM_COMMAND"] = previous

            self.assertEqual(report.trajectory_source, "isaac_ros_vslam")
            self.assertTrue((dataset_dir / "floor_map" / "floor_map.png").exists())
            self.assertTrue((dataset_dir / "floor_map" / "floor_map_debug.png").exists())

    def test_build_floor_map_can_reuse_precomputed_pose_track(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir) / "survey"
            _write_stereo_dataset(dataset_dir)

            report = build_floor_map(
                dataset_dir,
                dataset_dir / "floor_map",
                max_frames=1,
                pose_samples=[
                    Pose2D(timestamp_s=1.0, x_m=0.0, y_m=0.0, yaw_rad=0.0),
                    Pose2D(timestamp_s=3.0, x_m=0.2, y_m=0.0, yaw_rad=0.0),
                ],
            )

            self.assertEqual(report.trajectory_source, "precomputed_pose_json")
            self.assertTrue((dataset_dir / "floor_map" / "floor_map.png").exists())

    def test_navigation_map_uses_unknown_free_and_occupied_colors(self) -> None:
        pose = Pose2D(timestamp_s=0.0, x_m=0.0, y_m=0.0, yaw_rad=0.0)
        obstacle = Point2D(1.0, 0.0)

        image, _ = render_navigation_map(
            [(pose, [obstacle, obstacle, obstacle])],
            [pose],
            map_resolution_m=0.1,
            margin_m=0.5,
            free_ray_stride=1,
            robot_corridor_radius_m=0.2,
        )
        colors = set(image.getdata())

        self.assertIn((172, 181, 188), colors)
        self.assertIn((242, 246, 248), colors)
        self.assertIn((188, 48, 48), colors)
