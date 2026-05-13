# SN15 ROS 2 Production Revamp

## Direction

The production runtime should be a ROS 2 graph. The browser is only an operator client. Camera capture, VSLAM, mapping, Nav2 planning, safety state, and motor commands must be visible as ROS topics, services, actions, parameters, lifecycle state, diagnostics, and bags.

## Evidence Used

- ROS 2 managed nodes provide a standardized state machine and lifecycle control interface for bringup, restart, and inspection.
- ROS 2 QoS has a sensor-data profile that favors fresh samples over reliable delivery for high-rate camera/IMU streams.
- Luxonis documents the v3 Humble/Jazzy package names with the `_v3` suffix, so SN15 targets `depthai_ros_driver_v3` for OAK-D Pro bringup.
- NVIDIA Isaac ROS Visual SLAM consumes stereo image/camera-info topics and IMU, and publishes odometry/pose topics for the robot base frame.
- Nav2 exposes `NavigateToPose` as the high-level action interface for production navigation.
- Nav2 Jazzy's `navigation_launch.py` starts `velocity_smoother` and `collision_monitor` as managed Nav2 lifecycle nodes, so SN15 does not launch duplicate standalone instances.
- Nav2 Regulated Pure Pursuit includes collision detection and velocity regulation for service/industrial robots operating near obstacles.
- Nav2 footprint configuration uses the robot's 2D body outline for collision checking; SN15 uses a 0.60 m by 0.45 m rectangular footprint.
- `image_transport` is the ROS mechanism for transporting images and compressed streams without making the web UI part of the real-time path.

## Target Runtime Graph

- `depthai_ros_driver_v3`: owns OAK-D Pro USB, stereo, depth, IMU, TF from calibration, diagnostics.
- `isaac_ros_visual_slam`: owns visual-inertial odometry and map/odom/base transforms.
- `nav2_bringup`: owns costmaps, planner, controller, behavior server, lifecycle manager, velocity smoother, collision monitor, and `NavigateToPose`.
- Nav2 motion commands flow through `/cmd_vel_nav` -> `/cmd_vel_smoothed` -> `/sn15/collision_cmd_vel` -> `/sn15/safe_cmd_vel`.
- `sn15_safety_gate`: latched software e-stop gate between Collision Monitor `/sn15/collision_cmd_vel` and drive bridge `/sn15/safe_cmd_vel`.
- `sn15_drive_bridge`: subscribes `/sn15/safe_cmd_vel`, applies arming/watchdog/limits, then sends CAN frames.
- `sn15_round_trip_mission`: optional guarded action client that sends two explicit Nav2 `NavigateToPose` legs: goal first, then home only after the first leg succeeds.
- Operator UI: calls ROS actions/services through a bridge and subscribes low-rate state/map previews only when requested.

## Implementation Phases

1. Add ROS 2 package scaffolding, launch files, OAK-D Pro config, Isaac VSLAM config, Nav2 config, and a safety-gated `cmd_vel` drive bridge.
2. Build and dry-run launch without `real_drive`; verify topics, QoS, TF tree, stereo rate, IMU rate, and VSLAM odometry.
3. Enable `real_drive` only after the graph is healthy and the drive bridge safety token is present.
4. Replace direct web navigation calls with Nav2 `NavigateToPose` / `NavigateThroughPoses` action clients.
5. Record ROS bags for every survey/navigation run and generate persistent floor maps from ROS-native data products.
