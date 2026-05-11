from unittest import TestCase

from sn15_bringup.camera_info_sanitizer_core import CameraInfoSanitizerConfig, sanitized_distortion


class CameraInfoSanitizerCoreTests(TestCase):
    def test_truncates_oak_extended_distortion_coefficients_for_nitros(self) -> None:
        coefficients = tuple(float(index) for index in range(14))

        sanitized = sanitized_distortion(coefficients, CameraInfoSanitizerConfig(max_distortion_coefficients=8))

        self.assertEqual(sanitized, tuple(float(index) for index in range(8)))

    def test_preserves_short_distortion_vectors(self) -> None:
        coefficients = (0.1, 0.2, 0.3, 0.4, 0.5)

        sanitized = sanitized_distortion(coefficients, CameraInfoSanitizerConfig(max_distortion_coefficients=8))

        self.assertEqual(sanitized, coefficients)
