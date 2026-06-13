from __future__ import annotations

from pathlib import Path
import tempfile
from unittest import TestCase

from sn15_bringup.lidar_reference_explorer_core import (
    Pose2D,
    ReferenceExplorerConfig,
    build_reference_exploration_plan,
    load_map_yaml,
    world_to_cell,
)


class LidarReferenceExplorerCoreTests(TestCase):
    def test_load_map_yaml_flips_pgm_into_ros_map_coordinates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            yaml_path = _write_map(root, "map", [[0, 254], [254, 0]], origin=(0.0, 0.0), resolution=1.0)

            grid = load_map_yaml(yaml_path)

            self.assertEqual(grid.width, 2)
            self.assertEqual(grid.height, 2)
            self.assertEqual(world_to_cell(grid, 0.25, 0.25), (0, 0))
            self.assertEqual(grid.data[0], 0)
            self.assertEqual(grid.data[1], 100)
            self.assertEqual(grid.data[2], 100)
            self.assertEqual(grid.data[3], 0)

    def test_generates_staged_goals_near_oak_known_frontier(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference_yaml = _write_map(
                root,
                "reference",
                [
                    [254, 254, 254, 254, 254, 254],
                    [254, 254, 254, 254, 254, 254],
                    [254, 254, 254, 254, 254, 254],
                    [254, 254, 254, 254, 254, 254],
                ],
                origin=(0.0, 0.0),
                resolution=0.5,
            )
            oak_yaml = _write_map(
                root,
                "oak",
                [
                    [128, 128, 128, 128, 128, 128],
                    [128, 128, 128, 128, 128, 128],
                    [254, 254, 254, 128, 128, 128],
                    [254, 254, 254, 128, 128, 128],
                ],
                origin=(0.0, 0.0),
                resolution=0.5,
            )

            plan = build_reference_exploration_plan(
                load_map_yaml(reference_yaml),
                load_map_yaml(oak_yaml),
                Pose2D(0.25, 0.25, 0.0),
                Pose2D(0.25, 0.25, 0.0),
                ReferenceExplorerConfig(
                    sample_spacing_m=0.5,
                    reference_clearance_m=0.0,
                    oak_goal_clearance_m=0.0,
                    max_goal_distance_from_known_oak_free_m=0.80,
                    max_goals=5,
                    yaw_offset_rad=0.0,
                ),
            )

            self.assertGreater(plan.covered_samples, 0)
            self.assertGreater(plan.missing_samples, 0)
            self.assertGreaterEqual(len(plan.selected_goals), 1)
            for waypoint in plan.selected_goals:
                self.assertEqual(waypoint.status, "frontier_stage_goal")
                self.assertIsNotNone(waypoint.goal_pose)
                assert waypoint.goal_pose is not None
                self.assertLess(waypoint.goal_pose.x_m, waypoint.oak_target_pose.x_m + 0.51)

    def test_home_transform_aligns_lidar_reference_to_oak_home(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference_yaml = _write_map(root, "reference", [[254, 254, 254]], origin=(0.0, 0.0), resolution=1.0)
            oak_yaml = _write_map(root, "oak", [[254, 254, 128]], origin=(10.0, 0.0), resolution=1.0)

            plan = build_reference_exploration_plan(
                load_map_yaml(reference_yaml),
                load_map_yaml(oak_yaml),
                Pose2D(0.5, 0.5, 0.0),
                Pose2D(10.5, 0.5, 0.0),
                ReferenceExplorerConfig(
                    sample_spacing_m=1.0,
                    reference_clearance_m=0.0,
                    oak_goal_clearance_m=0.0,
                    max_goal_distance_from_known_oak_free_m=1.1,
                    max_goals=3,
                    yaw_offset_rad=0.0,
                ),
            )

            self.assertAlmostEqual(plan.transform.reference_to_oak(Pose2D(1.5, 0.5)).x_m, 11.5)


def _write_map(root: Path, stem: str, image_rows_top_to_bottom: list[list[int]], *, origin: tuple[float, float], resolution: float) -> Path:
    width = len(image_rows_top_to_bottom[0])
    height = len(image_rows_top_to_bottom)
    image_path = root / f"{stem}.pgm"
    payload = bytes(value for row in image_rows_top_to_bottom for value in row)
    image_path.write_bytes(b"P5\n%d %d\n255\n" % (width, height) + payload)
    yaml_path = root / f"{stem}.yaml"
    yaml_path.write_text(
        "\n".join(
            [
                f"image: {image_path.name}",
                "mode: trinary",
                f"resolution: {resolution}",
                f"origin: [{origin[0]}, {origin[1]}, 0]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.25",
                "",
            ]
        ),
        encoding="utf-8",
    )
    return yaml_path
