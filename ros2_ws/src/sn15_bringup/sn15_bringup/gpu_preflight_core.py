from __future__ import annotations

import ctypes
import ctypes.util
import subprocess
import time


class GpuPreflightError(RuntimeError):
    pass


def _run_nvidia_smi_query() -> str:
    last_completed: subprocess.CompletedProcess[str] | None = None
    for attempt in range(3):
        completed = subprocess.run(
            ["nvidia-smi", "-q"],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=5.0,
        )
        if completed.returncode == 0:
            return completed.stdout
        last_completed = completed
        if attempt < 2:
            time.sleep(0.5)
    assert last_completed is not None
    raise GpuPreflightError(
        f"nvidia-smi -q failed with exit code {last_completed.returncode}: {last_completed.stdout.strip()}"
    )


def validate_nvidia_smi_health(query_output: str) -> None:
    lowered = query_output.lower()
    if "gpu requires reset" in lowered:
        raise GpuPreflightError("NVIDIA GPU requires reset; Isaac ROS CUDA/NITROS cannot run safely")
    if "attached gpus" in lowered and "attached gpus                                          : 0" in lowered:
        raise GpuPreflightError("nvidia-smi reports zero attached GPUs")


def cuda_driver_device_count() -> int:
    lib_name = ctypes.util.find_library("cuda") or "libcuda.so.1"
    try:
        cuda = ctypes.CDLL(lib_name)
    except OSError as exc:
        raise GpuPreflightError(f"CUDA driver library is not loadable: {exc}") from exc

    result = int(cuda.cuInit(0))
    if result != 0:
        raise GpuPreflightError(f"CUDA driver initialization failed: cuInit returned {result}")

    count = ctypes.c_int()
    result = int(cuda.cuDeviceGetCount(ctypes.byref(count)))
    if result != 0:
        raise GpuPreflightError(f"CUDA device enumeration failed: cuDeviceGetCount returned {result}")
    return int(count.value)


def validate_cuda_preflight() -> None:
    validate_nvidia_smi_health(_run_nvidia_smi_query())
    count = cuda_driver_device_count()
    if count < 1:
        raise GpuPreflightError("CUDA driver reports zero usable GPUs")
