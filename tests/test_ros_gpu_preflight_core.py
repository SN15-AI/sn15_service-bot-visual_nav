from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.gpu_preflight_core import GpuPreflightError, validate_nvidia_smi_health


class GpuPreflightCoreTests(TestCase):
    def test_accepts_healthy_nvidia_smi_output(self) -> None:
        validate_nvidia_smi_health(
            """
            Attached GPUs                                          : 1
            GPU 00000000:01:00.0
                Product Name                                      : NVIDIA GeForce RTX 3070
                Performance State                                : P8
            """
        )

    def test_rejects_gpu_reset_required_state(self) -> None:
        with self.assertRaisesRegex(GpuPreflightError, "requires reset"):
            validate_nvidia_smi_health(
                """
                Attached GPUs                                          : 1
                GPU 00000000:01:00.0
                    Performance State                                  : GPU requires reset
                """
            )

    def test_rejects_zero_attached_gpus(self) -> None:
        with self.assertRaisesRegex(GpuPreflightError, "zero attached GPUs"):
            validate_nvidia_smi_health("Attached GPUs                                          : 0")
