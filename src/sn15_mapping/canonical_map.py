from __future__ import annotations

import argparse
import json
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


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export a generated survey floor map as the current canonical SN15 map.")
    parser.add_argument("survey_dir", type=Path)
    parser.add_argument("--output", type=Path, default=Path("data/maps/current"))
    parser.add_argument("--rotation-deg", type=float, default=0.0)
    parser.add_argument("--scale", type=float, default=1.0)
    parser.add_argument("--origin-x-m", type=float, default=0.0)
    parser.add_argument("--origin-y-m", type=float, default=0.0)
    parser.add_argument("--yaw-offset-deg", type=float, default=0.0)
    args = parser.parse_args(argv)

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
    print(json.dumps(asdict(report), indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
