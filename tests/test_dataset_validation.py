import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_camera.validate_dataset import validate_dataset


class DatasetValidationTests(TestCase):
    def test_accepts_valid_manifest(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir)
            (dataset_dir / "calibration.json").write_text("{}", encoding="utf-8")
            for stream, encoding, payload in (
                ("rgb", "rgb8", b"\x01" * 12),
                ("left", "mono8", b"\x02" * 4),
                ("right", "mono8", b"\x03" * 4),
                ("depth", "depth_u16_le", b"\x01\x00" * 4),
            ):
                stream_dir = dataset_dir / stream
                stream_dir.mkdir()
                (stream_dir / "00000000.bin").write_bytes(payload)
                (stream_dir / "00000000.json").write_text(
                    json.dumps(
                        {
                            "timestamp_ns": 1_000_000_000,
                            "sequence": 0,
                            "width": 2,
                            "height": 2,
                            "encoding": encoding,
                            "payload_file": "00000000.bin",
                            "depth_valid_ratio": 1.0 if stream == "depth" else None,
                        }
                    ),
                    encoding="utf-8",
                )
            (dataset_dir / "imu.jsonl").write_text(
                json.dumps({"timestamp_ns": 1_000_000_000}) + "\n",
                encoding="utf-8",
            )
            for stream in ("features_left", "features_right"):
                (dataset_dir / f"{stream}.jsonl").write_text(
                    json.dumps(
                        {
                            "stream": stream,
                            "timestamp_ns": 1_000_000_000,
                            "sequence": 0,
                            "features": [{"id": idx, "x": float(idx), "y": 1.0} for idx in range(32)],
                        }
                    )
                    + "\n",
                    encoding="utf-8",
                )
            (dataset_dir / "manifest.json").write_text(
                json.dumps(
                    {
                        "capabilities": {
                            "booted_usb_speed": "UsbSpeed.SUPER",
                            "has_stereo": True,
                            "has_imu": True,
                        },
                        "health": {"ok": True, "avg_depth_valid_ratio": 0.5},
                        "frame_counts": {
                            "rgb": 1,
                            "left": 1,
                            "right": 1,
                            "depth": 1,
                            "imu": 1,
                            "features_left": 1,
                            "features_right": 1,
                        },
                        "metadata_files": {"calibration": "calibration.json"},
                    }
                ),
                encoding="utf-8",
            )

            result = validate_dataset(dataset_dir)

            self.assertTrue(result.ok, result.problems)

            feature_result = validate_dataset(dataset_dir, require_feature_tracks=True)

            self.assertTrue(feature_result.ok, feature_result.problems)

    def test_rejects_non_superspeed_dataset(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir)
            (dataset_dir / "manifest.json").write_text(
                json.dumps(
                    {
                        "capabilities": {
                            "booted_usb_speed": "UsbSpeed.HIGH",
                            "has_stereo": True,
                            "has_imu": True,
                        },
                        "health": {"ok": True, "avg_depth_valid_ratio": 0.5},
                        "frame_counts": {"rgb": 1, "left": 1, "right": 1, "depth": 1, "imu": 1},
                        "metadata_files": {},
                    }
                ),
                encoding="utf-8",
            )

            result = validate_dataset(dataset_dir)

            self.assertFalse(result.ok)
