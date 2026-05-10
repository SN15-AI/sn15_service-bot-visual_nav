from __future__ import annotations

import sys

from sn15_bringup.gpu_preflight_core import GpuPreflightError, validate_cuda_preflight


def main() -> int:
    try:
        validate_cuda_preflight()
    except GpuPreflightError as exc:
        print(f"SN15 GPU preflight failed: {exc}", file=sys.stderr)
        return 2

    print("SN15 GPU preflight passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
