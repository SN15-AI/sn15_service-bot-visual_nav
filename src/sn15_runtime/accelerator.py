from __future__ import annotations

import os
import shutil
import subprocess
from dataclasses import dataclass


@dataclass(frozen=True)
class AcceleratorPolicy:
    prefer_gpu: bool
    gpu_required: bool
    selected: str
    reason: str


def select_accelerator(prefer_gpu: bool = True, gpu_required: bool = False) -> AcceleratorPolicy:
    """Select the compute backend for offloadable workloads.

    This intentionally uses deployment-level checks rather than importing a
    heavy ML framework. Perception modules should call this before selecting
    CUDA/TensorRT/CPU execution providers.
    """

    if not prefer_gpu:
        return AcceleratorPolicy(False, gpu_required, "cpu", "GPU preference disabled")

    cuda_visible = os.environ.get("CUDA_VISIBLE_DEVICES")
    if cuda_visible == "":
        reason = "CUDA_VISIBLE_DEVICES is empty"
        if gpu_required:
            raise RuntimeError(reason)
        return AcceleratorPolicy(prefer_gpu, gpu_required, "cpu", reason)

    if shutil.which("nvidia-smi") is None:
        reason = "nvidia-smi not found"
        if gpu_required:
            raise RuntimeError(reason)
        return AcceleratorPolicy(prefer_gpu, gpu_required, "cpu", reason)

    result = subprocess.run(
        ["nvidia-smi", "-L"],
        check=False,
        capture_output=True,
        text=True,
        timeout=5,
    )
    if result.returncode == 0 and result.stdout.strip():
        return AcceleratorPolicy(prefer_gpu, gpu_required, "cuda", result.stdout.strip())

    reason = (result.stderr or result.stdout).strip() or "nvidia-smi did not report a GPU"
    if gpu_required:
        raise RuntimeError(reason)
    return AcceleratorPolicy(prefer_gpu, gpu_required, "cpu", reason)

