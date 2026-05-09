from __future__ import annotations

import json
import tempfile
from pathlib import Path
from unittest import TestCase

from PIL import Image

from sn15_mapping.canonical_map import MapAlignment, export_canonical_map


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

