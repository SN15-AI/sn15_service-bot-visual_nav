# sn15-chinna

Code repository for the SN15 indoor service bot.

The stack is being built as a vision-first autonomy system for restaurant and closed-space navigation on an NVIDIA RTX mini-PC with a Luxonis OAK-D Pro stereo camera.

## Current Contents

- `docs/repo_map.md`: cleaned repository map for code layout, map assets, navigation flow, and test entrypoints.
- `docs/research/vision_navigation_stack.md`: research-backed architecture and deployment plan.
- `docs/research/oak_native_mapping_2026-05-30.md`: OAK-native mapping workflow that replaces the temporary lidar map dependency.
- `config/sn15_service_bot.yaml`: first robot, camera, mapping, navigation, and safety configuration.
- `src/sn15_navigation`: hardware-independent navigation core.
- `tests`: deterministic unit tests for mapping, planning, control, and safety primitives.

## Local Verification

```bash
python3 -m venv .venv
env -u PYTHONPATH .venv/bin/python -m pip install -r requirements-dev.txt
env -u PYTHONPATH .venv/bin/python -m pip install -e .
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/sn15_bringup:$PWD/ros2_ws/src/sn15_patrol:$PWD/src:${PYTHONPATH:-}"
.venv/bin/python -m unittest discover -s tests
```

## Camera Dataset Recording

Use the synthetic source for CI and recorder validation:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_camera.recorder --source synthetic --duration 2 --output data/runs/smoke_synthetic
```

Use the real OAK-D Pro when connected:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_camera.recorder --source depthai --duration 60 --warmup 3 --output data/runs/oakd_001
```

The recorder defaults to DepthAI's automatic USB speed selection. Use `--usb-speed high` only as a fallback when deliberately forcing USB2 for troubleshooting.

Validate a dataset before using it for SLAM or mapping:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_camera.validate_dataset data/runs/oakd_001
```

Inspect replay/synchronization metrics:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_camera.dataset data/runs/oakd_001
```

Project a recorded depth frame into a local occupancy grid:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_mapping.depth_projector data/runs/oakd_001
```

Evaluate several valid depth frames:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_mapping.depth_projector data/runs/oakd_001 --max-frames 20
```

Run the offline local navigation pipeline on one recorded depth frame:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_navigation.local_pipeline data/runs/oakd_001 --frame-index 9
```

Evaluate local navigation over multiple valid frames:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_navigation.local_pipeline data/runs/oakd_001 --max-frames 20
```

Run live read-only shadow mode. This computes perception, planning, and safety commands but does not actuate motors:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_shadow.runner --duration 10 --warmup 2 --fps 10 --sample-stride 6 --resolution-m 0.10 --goal-forward-m 2.5 --min-processed-frames 10 --max-processing-ms 300
```

Exercise the guarded drive interface. The default backend is `NullDrive`, which never actuates hardware:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.interface --linear 0.2
env -u PYTHONPATH .venv/bin/python -m sn15_drive.interface --arm-token ARM_SN15_DRIVE --linear 0.2
```

Drive commands can be audited with a JSONL journal and can be fail-latched through software E-stop:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.interface --journal data/runs/drive_audit.jsonl --linear 0.2
env -u PYTHONPATH .venv/bin/python -m sn15_drive.interface --journal data/runs/drive_audit.jsonl --estop operator_stop
```

The differential-drive backend currently exists only behind a fake transport contract:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.differential --arm-token ARM_SN15_DRIVE --linear 0.2 --angular 0.1
```

The four-inch CANalyst motor encoder can also be exercised against a fake CAN-frame transport. This verifies the motor CAN frame bytes without opening the CAN adapter:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.four_inch_canalyst --arm-token ARM_SN15_DRIVE --linear 0.2 --angular 0.1
```

The guarded hardware bring-up command defaults to dry-run and prints the single zero-velocity frame. Real hardware mode opens CANalyst only after the arm token, explicit confirmation, preflight, audit log, and prior successful adapter-health stage are present:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.hardware_bringup
env -u PYTHONPATH .venv/bin/python -m sn15_drive.hardware_bringup --audit-log data/runs/drive_safety_audit.jsonl
env -u PYTHONPATH .venv/bin/python -m sn15_drive.adapter_health --real-hardware --arm-token ARM_SN15_DRIVE --confirm CANALYST_OPEN_CLOSE --audit-log data/runs/drive_safety_audit.jsonl
env -u PYTHONPATH .venv/bin/python -m sn15_drive.hardware_bringup --real-hardware --arm-token ARM_SN15_DRIVE --confirm CANALYST_ZERO_ONLY --audit-log data/runs/drive_safety_audit.jsonl
```

Limited-motion bring-up is separately gated and capped to `0.08 m/s`, `0.25 rad/s`, and `0.5 s`. Real hardware mode also requires a prior successful zero bring-up in the same audit log. Dry-run prints the zero-command-zero frame sequence without opening hardware:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.limited_motion --linear 0.02 --duration 0.1
env -u PYTHONPATH .venv/bin/python -m sn15_drive.limited_motion --linear 0.02 --duration 0.1 --audit-log data/runs/drive_safety_audit.jsonl
env -u PYTHONPATH .venv/bin/python -m sn15_drive.limited_motion --real-hardware --arm-token ARM_SN15_DRIVE --confirm CANALYST_LIMITED_MOTION --linear 0.02 --duration 0.1 --audit-log data/runs/drive_safety_audit.jsonl
```

Discover serial/CAN transport candidates in read-only mode:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.transport_probe
```

The current reference robot drive path is a CANalyst-II USB CAN adapter, not SocketCAN. A missing `can0` is therefore expected for that setup. Probe the adapter facts without opening the adapter or transmitting motor frames:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.canalyst_probe
env -u PYTHONPATH .venv/bin/python -m sn15_drive.preflight
env -u PYTHONPATH .venv/bin/python -m sn15_drive.readiness
env -u PYTHONPATH .venv/bin/python -m sn15_drive.adapter_health
env -u PYTHONPATH .venv/bin/python -m sn15_drive.can_monitor
env -u PYTHONPATH .venv/bin/python -m sn15_drive.status_query
```

The adapter health command defaults to dry-run. Real mode opens and closes the CANalyst channel but sends no motor frames:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_drive.adapter_health --real-hardware --arm-token ARM_SN15_DRIVE --confirm CANALYST_OPEN_CLOSE --audit-log data/runs/drive_safety_audit.jsonl
```

Reference facts captured in `config/sn15_service_bot.yaml`: CANalyst-II USB VID/PID `04d8:0053`, 500 kbit/s, channel `0`, standard motor CAN ID `0x601`. Real actuation remains disabled by default.

If this runs inside a container, the OAK-D USB bus must be passed through. DepthAI reports this container hint when it cannot see USB devices:

```bash
-v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule='c 189:* rmw'
```

## Runtime Diagnostics

Check whether this process can see the OAK-D USB bus, DepthAI devices, and NVIDIA GPU:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_diagnostics.system
```

USB speed must be interpreted after DepthAI boots the device. `03e7:2485` at `480M` is the unbooted Movidius bootloader state. A successfully booted OAK on SuperSpeed re-enumerates as `03e7:f63b` / Luxonis Device at `5000M` and DepthAI should report `UsbSpeed.SUPER`. If diagnostics fail with `/dev/bus/usb` missing or "USB protocol not available", the process is sandboxed away from USB even if the host itself is healthy.

GPU policy is strict for production perception: visual SLAM, neural inference, and dense mapping should use CUDA/TensorRT when the GPU is visible. CPU fallback is acceptable for tests and degraded diagnostics, not for production navigation performance.

## OAK-Native Mapping

The lidar-generated static map is a temporary background map only. For production OAK-only navigation, build the map with the OAK-D Pro so mapping and localization use the same sensor modality:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_mapping.launch.py use_rviz:=true
```

Save the mapping result:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
scripts/save_oak_vision_map maps/sn15_fresh_nav_map
```

This uses Isaac VSLAM for `odom -> base_link`, OAK stereo depth projected to `/oak/rgbd/scan`, and `slam_toolbox` as the `map -> odom` authority while mapping.

The VSLAM path keeps RGB and pointcloud disabled by default, enables DepthAI synced stereo pair output, and runs the mono converters plus Isaac VSLAM in one component container to avoid extra stereo image hops.

For guarded autonomous map collection, use the OAK autonomous mapping launch. It uses a bounded coverage sweep and saves the map when the sweep exits:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_autonomous_mapping.launch.py \
  coverage_sweep_confirm:=SN15_COVERAGE_SWEEP \
  map_save_prefix:=maps/oak_vision_autonomous_v1 \
  real_drive:=False
```

Set `real_drive:=True arm_token:=ARM_SN15_DRIVE drive_confirm:=ROAST_COMPATIBLE_MOTION` only with a clear test area and a human holding the physical e-stop.

## Direction

The first production target is a ROS 2-compatible pipeline:

1. OAK-D Pro RGB, stereo depth, and IMU acquisition with health monitoring.
2. Stereo visual-inertial odometry/SLAM.
3. Depth-based local 3D/2D mapping and obstacle reasoning.
4. Costmap planning and pure-pursuit/local-control safety gate.
5. Restaurant-specific behavior execution, docking, and dataset replay.

Drive bring-up follows the mapping-first policy in `docs/research/mapping_first_bringup.md`: open-loop CAN command acceptance is not enough to prove safe motion. Whole-floor mapping should proceed from OAK-D Pro datasets and SLAM validation before autonomous drive expansion.
