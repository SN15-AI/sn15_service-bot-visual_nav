# Post-Upgrade Verification - 2026-05-13

## Platform

- OS: Ubuntu 24.04.4 LTS (`noble`)
- Active ROS environment: ROS 2 Jazzy
- Installed ROS distros: `humble`, `jazzy`
- NVIDIA driver: 580.142
- CUDA runtime reported by NVIDIA-SMI: 13.0
- GPU: NVIDIA GeForce RTX 3070 Laptop GPU, 8 GiB
- Python: 3.12.3

## ROS / Isaac Packages

Verified installed package set includes:

- `ros-jazzy-depthai-ros-v3` 3.1.1
- `ros-jazzy-isaac-ros-visual-slam` 4.2.0
- `ros-jazzy-isaac-ros-nvblox` 4.2.0
- `ros-jazzy-nvblox-nav2` 4.2.0
- `ros-jazzy-nav2-bringup` 1.3.11
- `isaac-ros-cli` 2.1.1

Resolved ROS packages:

- `depthai_ros_driver_v3`
- `isaac_ros_visual_slam`
- `nvblox_ros`
- `nvblox_nav2`

## Build And Tests

- `colcon build --symlink-install` in `ros2_ws`: passed for:
  - `sn15_bringup`
  - `sn15_rviz_plugins`
- `pytest -q`: `303 passed`
- `python3 -m sn15_diagnostics.system`: passed with current expected OAK USB speed set to `HIGH`

## Hardware Checks

- DepthAI Python: 2.29.0.0
- OAK-D Pro W detected:
  - MXID: `194430101169771300`
  - unbooted device visible as `03e7:2485`
- Forcing DepthAI with `dai.UsbSpeed.SUPER` still booted as `UsbSpeed.HIGH`.
- Linux USB topology currently places the OAK on a 480M path.

## Important Follow-Up

The runtime now accepts OAK `HIGH` speed because that is what the upgraded host currently provides. This keeps diagnostics and launch behavior aligned with reality, but it is not the desired production camera transport. Before high-speed autonomous navigation, fix the physical USB path or host topology so DepthAI boots as `UsbSpeed.SUPER`, then change the expected speed and OAK launch config back to `SUPER`.

