from __future__ import annotations

import json
import tempfile
from pathlib import Path
from unittest import TestCase

from PIL import Image

from sn15_mapping.map_annotations import (
    MapAnnotations,
    MapContractError,
    MapPoint,
    NamedGoal,
    PolygonZone,
    build_path_preview,
    load_annotations,
    load_canonical_grid,
    path_to_payload,
    pixel_to_world,
    save_annotations,
    suggest_path_preview,
)


class MapAnnotationTests(TestCase):
    def test_saves_loads_and_plans_around_keepout_zone(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            canonical_dir = self._make_open_map(Path(tmp), width=30, height=20)
            annotations = MapAnnotations(
                zones=[
                    PolygonZone(
                        id="counter",
                        label="Counter",
                        zone_type="keepout",
                        points=[
                            MapPoint(0.9, 0.2),
                            MapPoint(1.1, 0.2),
                            MapPoint(1.1, 1.5),
                            MapPoint(0.9, 1.5),
                        ],
                    )
                ],
                goals=[NamedGoal(id="dock", label="Dock", pose=MapPoint(0.2, 0.2))],
            )

            save_annotations(canonical_dir, annotations)
            loaded = load_annotations(canonical_dir)
            grid, metadata = load_canonical_grid(canonical_dir, loaded)
            preview = build_path_preview(
                canonical_dir,
                MapPoint(0.2, 0.2),
                MapPoint(2.6, 0.2),
                robot_radius_m=0.0,
                annotations=loaded,
            )
            payload = path_to_payload(preview, metadata)

            self.assertEqual(len(loaded.keepout_zones()), 1)
            self.assertGreater(grid.get(grid.world_to_cell(MapPoint(1.0, 0.8).point())), 0)
            self.assertTrue(all(not (0.9 <= point.x_m <= 1.1 and 0.2 <= point.y_m <= 1.5) for point in preview.path))
            self.assertGreater(preview.distance_m, 2.0)
            self.assertEqual(payload["format"], "sn15_path_preview_v1")
            self.assertEqual(len(payload["path_pixels"]), len(preview.path))

    def test_pixel_to_world_uses_bottom_left_map_origin(self) -> None:
        metadata = {"width_px": 10, "height_px": 8, "resolution_m": 0.05, "origin_x_m": 1.0, "origin_y_m": 2.0}

        point = pixel_to_world(metadata, 0, 0)

        self.assertAlmostEqual(point.x_m, 1.025)
        self.assertAlmostEqual(point.y_m, 2.375)

    def test_rejects_unreachable_goal(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            canonical_dir = self._make_open_map(Path(tmp), width=12, height=12)
            annotations = MapAnnotations(
                zones=[
                    PolygonZone(
                        id="wall",
                        label="Wall",
                        points=[MapPoint(0.45, 0.0), MapPoint(0.65, 0.0), MapPoint(0.65, 1.2), MapPoint(0.45, 1.2)],
                    )
                ]
            )
            save_annotations(canonical_dir, annotations)

            with self.assertRaises(MapContractError):
                build_path_preview(canonical_dir, MapPoint(0.1, 0.1), MapPoint(1.0, 0.1), robot_radius_m=0.0, snap_radius_m=0.0)

    def test_snaps_start_to_nearest_traversable_cell(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            canonical_dir = self._make_open_map(Path(tmp), width=16, height=12)
            annotations = MapAnnotations(
                zones=[
                    PolygonZone(
                        id="small_block",
                        label="Small Block",
                        points=[MapPoint(0.1, 0.1), MapPoint(0.3, 0.1), MapPoint(0.3, 0.3), MapPoint(0.1, 0.3)],
                    )
                ]
            )
            save_annotations(canonical_dir, annotations)

            preview = build_path_preview(canonical_dir, MapPoint(0.2, 0.2), MapPoint(1.2, 0.2), robot_radius_m=0.0, snap_radius_m=0.4)

            self.assertNotEqual(preview.start, MapPoint(0.2, 0.2))
            self.assertIn("start was moved to the nearest traversable map cell", preview.warnings)
            self.assertGreater(len(preview.path), 2)

    def test_suggests_valid_path_from_traversable_component(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            canonical_dir = self._make_open_map(Path(tmp), width=18, height=12)

            preview = suggest_path_preview(canonical_dir, robot_radius_m=0.0)

            self.assertGreater(len(preview.path), 2)
            self.assertGreater(preview.distance_m, 1.0)
            self.assertIn("auto-selected traversable start and goal from the current inflated map", preview.warnings)

    def test_loads_ros_static_map_yaml_for_planning(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            image = Image.new("L", (4, 3), 255)
            pixels = image.load()
            pixels[1, 1] = 0
            image.save(root / "floor.pgm")
            map_yaml = root / "floor.yaml"
            map_yaml.write_text(
                "image: floor.pgm\nmode: trinary\nresolution: 0.5\norigin: [-1.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
                encoding="utf-8",
            )

            grid, metadata = load_canonical_grid(map_yaml)

            self.assertEqual(grid.width, 4)
            self.assertEqual(grid.height, 3)
            self.assertEqual(metadata["source_survey"], "floor")
            self.assertEqual(grid.origin_x_m, -1.0)
            self.assertEqual(grid.get(grid.world_to_cell(MapPoint(-0.25, -1.25).point())), 100)

    @staticmethod
    def _make_open_map(root: Path, *, width: int, height: int) -> Path:
        canonical_dir = root / "current"
        canonical_dir.mkdir(parents=True)
        Image.new("RGB", (width, height), (236, 239, 241)).save(canonical_dir / "map.png")
        (canonical_dir / "map.json").write_text(
            json.dumps(
                {
                    "format": "sn15_canonical_occupancy_map_v1",
                    "source_survey": "survey_test",
                    "image": "map.png",
                    "width_px": width,
                    "height_px": height,
                    "resolution_m": 0.1,
                    "origin_x_m": 0.0,
                    "origin_y_m": 0.0,
                    "alignment": {"rotation_deg": 0.0, "scale": 1.0},
                }
            ),
            encoding="utf-8",
        )
        return canonical_dir
