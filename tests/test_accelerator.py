from unittest import TestCase
from unittest.mock import patch

from sn15_runtime.accelerator import select_accelerator


class AcceleratorPolicyTests(TestCase):
    def test_selects_cpu_when_gpu_preference_disabled(self) -> None:
        policy = select_accelerator(prefer_gpu=False)

        self.assertEqual(policy.selected, "cpu")

    @patch("sn15_runtime.accelerator.shutil.which", return_value=None)
    def test_required_gpu_raises_when_nvidia_smi_missing(self, _which) -> None:
        with self.assertRaises(RuntimeError):
            select_accelerator(prefer_gpu=True, gpu_required=True)

