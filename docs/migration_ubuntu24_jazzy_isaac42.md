# Ubuntu 24.04 / ROS Jazzy / Isaac ROS 4.2 Migration

This branch migrates the SN15 bot runtime from the current Ubuntu 22.04,
ROS 2 Humble, Isaac ROS 3.x, CUDA 12.x stack to the current compatible LTS
robotics target:

- Ubuntu 24.04 LTS Noble
- ROS 2 Jazzy Jalisco
- Isaac ROS 4.2
- NVIDIA driver 580 or newer
- CUDA 13.0 or newer
- TensorRT 10.13.2.6

## Evidence

- Ubuntu release upgrader on the current host offers `24.04.4 LTS` from
  `22.04.5 LTS`, making Noble the supported next LTS hop.
- ROS 2 Jazzy deb packages are officially available for Ubuntu Noble 24.04
  on amd64 and arm64:
  https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
- Isaac ROS 4.2 lists x86_64 support for Ampere-or-newer NVIDIA GPUs with
  8 GB VRAM or higher, Ubuntu 24.04, CUDA 13.0+, and NVIDIA driver 580+.
  Isaac ROS 4.2 packages are designed and tested for ROS 2 Jazzy:
  https://nvidia-isaac-ros.github.io/v/release-4.2/getting_started/index.html
- DepthAI ROS v3 supports Humble and Jazzy with the `_v3` package names,
  including `depthai_ros_driver_v3` and `ros-$ROS_DISTRO-depthai-ros-v3`:
  https://docs.luxonis.com/software-v3/depthai/ros/

## Local Project Impact

The previous production runtime used hardcoded Humble-era locations:

- `/opt/ros/humble`
- Isaac ROS release-3 apt packages such as
  `ros-humble-isaac-ros-visual-slam`
- `/usr/local/cuda-12.2`
- `/opt/nvidia/vpi3`
- Jetson x86 repository `r36.2`

The migrated runtime defaults to Jazzy-compatible paths and can still be
overridden with environment variables during validation:

- `SN15_ROS_DISTRO`
- `SN15_CUDA_ROOT`
- `SN15_VPI_ROOT`
- `SN15_ISAAC_GXF_ROOT`

## Host Migration Order

Do not run the OS upgrade until the repo migration tests pass on this branch.

1. Back up the host and create recovery media.
2. Disable Jammy third-party apt sources:
   ROS Humble, Isaac ROS release-3, CUDA Ubuntu 22.04, Jetson r36.2,
   graphics-drivers PPA, deadsnakes, and any other Jammy-only source.
3. Remove or resolve held NVIDIA 560 packages.
4. Fully update Ubuntu 22.04.
5. Run `do-release-upgrade` to Ubuntu 24.04 LTS.
6. Reboot and verify `nvidia-smi`.
7. Install ROS 2 Jazzy using the official ROS deb instructions.
8. Install the NVIDIA driver 580+ and CUDA 13.0+ from the Ubuntu 24.04 CUDA
   repository.
9. Install Isaac ROS 4.2 dependencies and packages for Jazzy.
10. Install DepthAI ROS v3 packages for Jazzy.
11. Rebuild `ros2_ws` and run the SN15 validation sequence.

## Validation Sequence

1. `nvidia-smi`
2. `python -m sn15_diagnostics.system`
3. `ros2 pkg prefix isaac_ros_visual_slam`
4. `ros2 pkg prefix isaac_ros_nvblox`
5. `ros2 pkg prefix depthai_ros_driver_v3`
6. `colcon build --symlink-install` from `ros2_ws`
7. `ros2 launch sn15_bringup sn15_vision_nav.launch.py require_cuda:=True`

