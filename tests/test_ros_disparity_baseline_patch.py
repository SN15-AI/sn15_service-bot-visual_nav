from pathlib import Path
import sys
from unittest import TestCase

import numpy as np
from sensor_msgs.msg import CameraInfo
from stereo_msgs.msg import DisparityImage

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.disparity_baseline_patch import _baseline_from_camera_info, _depth_image_from_disparity, _valid_baseline


class DisparityBaselinePatchTests(TestCase):
    def test_rejects_zero_and_out_of_range_baseline(self) -> None:
        self.assertIsNone(_valid_baseline(0.0, 0.01, 0.20))
        self.assertIsNone(_valid_baseline(0.50, 0.01, 0.20))
        self.assertAlmostEqual(_valid_baseline(-0.075, 0.01, 0.20) or 0.0, 0.075)

    def test_derives_baseline_from_projection_matrix_tx(self) -> None:
        left = CameraInfo()
        left.p = [214.0, 0.0, 243.0, -16.05, 0.0, 205.0, 150.0, 0.0, 0.0, 0.0, 1.0, 0.0]

        baseline = _baseline_from_camera_info(left, None, 0.01, 0.20)

        self.assertAlmostEqual(baseline or 0.0, 0.075, places=3)

    def test_prefers_two_camera_projection_difference_when_available(self) -> None:
        left = CameraInfo()
        right = CameraInfo()
        left.p = [200.0, 0.0, 0.0, -2.0, 0.0, 200.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        right.p = [200.0, 0.0, 0.0, -17.0, 0.0, 200.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]

        baseline = _baseline_from_camera_info(left, right, 0.01, 0.20)

        self.assertAlmostEqual(baseline or 0.0, 0.075)

    def test_converts_disparity_to_metric_depth_image(self) -> None:
        msg = DisparityImage()
        msg.f = 200.0
        msg.t = 0.075
        msg.image.height = 2
        msg.image.width = 3
        msg.image.encoding = "32FC1"
        msg.image.step = 12
        msg.image.data = np.array([[10.0, 5.0, 0.0], [np.inf, 30.0, 1.0]], dtype=np.float32).tobytes()

        depth = _depth_image_from_disparity(msg, max_depth_m=10.0)
        values = np.frombuffer(depth.data, dtype=np.float32).reshape((2, 3))

        self.assertEqual(depth.encoding, "32FC1")
        self.assertEqual(depth.step, 12)
        self.assertAlmostEqual(float(values[0, 0]), 1.5)
        self.assertAlmostEqual(float(values[0, 1]), 3.0)
        self.assertAlmostEqual(float(values[1, 1]), 0.5)
        self.assertEqual(float(values[0, 2]), 0.0)
        self.assertEqual(float(values[1, 0]), 0.0)
        self.assertEqual(float(values[1, 2]), 0.0)
