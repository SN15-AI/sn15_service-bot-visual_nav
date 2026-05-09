import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from sn15_camera.dataset import RecordedDataset


class DatasetReplayTests(TestCase):
    def test_report_indexes_streams_and_syncs_frames(self) -> None:
        with TemporaryDirectory() as tmpdir:
            dataset_dir = Path(tmpdir)
            (dataset_dir / "manifest.json").write_text(
                json.dumps({"health": {"ok": True}}),
                encoding="utf-8",
            )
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
            (dataset_dir / "features_left.jsonl").write_text(
                json.dumps(
                    {
                        "stream": "features_left",
                        "timestamp_ns": 1_000_000_000,
                        "sequence": 0,
                        "features": [{"id": idx, "x": float(idx), "y": 1.0} for idx in range(32)],
                    }
                )
                + "\n",
                encoding="utf-8",
            )

            report = RecordedDataset(dataset_dir).report()

            self.assertEqual(report.stream_counts["rgb"], 1)
            self.assertEqual(report.stream_counts["imu"], 1)
            self.assertEqual(report.synced_sets, 1)
            self.assertEqual(report.avg_depth_valid_ratio, 1.0)
            self.assertEqual(report.avg_tracked_features["features_left"], 32.0)
