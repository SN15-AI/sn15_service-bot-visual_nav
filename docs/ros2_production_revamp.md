# SN15 ROS 2 Production Revamp

## Direction

The production runtime should be a ROS 2 graph. The browser is only an operator client. Camera capture, VSLAM, mapping, Nav2 planning, safety state, and motor commands must be visible as ROS topics, services, actions, parameters, lifecycle state, diagnostics, and bags.

## Evidence Used

- ROS 2 managed nodes provide a standardized state machine and lifecycle control interface for bringup, restart, and inspection.
- ROS 2 QoS has a sensor-data profile that favors fresh samples over reliable delivery for high-rate camera/IMU streams.
- Luxonis documents the v3 Humble/Jazzy package names with the `_v3` suffix, so SN15 targets `depthai_ros_driver_v3` for OAK-D Pro bringup.
- NVIDIA Isaac ROS Visual SLAM consumes stereo image/camera-info topics and IMU, and publishes odometry/pose topics for the robot base frame.
- Nav2 exposes `NavigateToPose` as the high-level action interface for production navigation.
- ROS 2 action cancellation treats an empty goal ID with a zero timestamp as cancel-all; SN15 Go Home uses that only as a mission handoff primitive, waits for the cancel response or a bounded timeout, then sends the saved-home goal. This prevents an old cancel-all request from racing and aborting the replacement goal.
- Nav2 `NavigateToPose` results include `error_code` and `error_msg`; SN15 republishes those fields in Go Home state so failed navigation can be debugged from the ROS graph instead of from status numbers alone.
- Nearby saved-home corrections use a bounded local pose servo instead of forcing every short correction through global planning, rotation shimming, and recovery behaviors. Long-range goals still use Nav2; the short-range mode is gated by fresh map pose, maximum distance, bounded velocity, no-progress timeout, and drift guard.
- Startup localization has an explicit pose-source policy. When the launch is configured to assume the robot starts at saved home, `home.json` takes priority over last-known live pose, so stale `current_pose.json` cannot silently move the map-frame robot away from the physical home position after a restart.
- OAK-D Pro is configured with the DepthAI ROS `driver.i_usb_speed: SUPER` override. Luxonis documents `HIGH` as USB2 and `SUPER` as the USB3-class mode; production VIO/depth should not be endurance-tested with the camera forced into USB2 transport.
- `sn15_oak_usb_monitor` checks the kernel USB topology for the booted Luxonis runtime device and requests the safety gate e-stop when real-drive operation is running below 5 Gb/s. This makes camera transport a hard runtime safety condition, not only a launch log line.
- Nav2 Jazzy's `navigation_launch.py` starts `velocity_smoother` and `collision_monitor` as managed Nav2 lifecycle nodes, so SN15 does not launch duplicate standalone instances.
- Nav2 Regulated Pure Pursuit includes collision detection and velocity regulation for service/industrial robots operating near obstacles.
- Nav2 Controller Server supports `failure_tolerance` for bounded transient controller-plugin failures. SN15 uses this to tolerate short-lived depth/costmap collision classifications while keeping Collision Monitor as the independent hard stop path.
- Nav2 Regulated Pure Pursuit is a path tracker; Nav2's own notes say larger or non-circular robots need followable global paths, so SN15 uses SmacPlanner2D rather than NavFn for smoother, cost-aware paths before control.
- Nav2 ObstacleLayer consumes LaserScan/PointCloud observations for marking and raytracing dynamic obstacles in costmaps; SN15 feeds the OAK depth-derived `/oak/rgbd/scan` into both local and global costmaps so newly placed path blockers can trigger local avoidance and global replanning.
- Nav2 ObstacleLayer observation persistence is kept short for OAK depth so transient stereo speckles decay quickly; persistent physical obstacles remain marked because fresh depth observations keep refreshing them.
- SmacPlanner2D warns when inflation is smaller than half the robot's largest cross-section for non-circular collision checking; SN15 uses a 0.45 m inflation radius for the 0.60 m x 0.45 m footprint plus costmap discretization margin.
- Nav2 ObstacleLayer uses `tf2_ros::MessageFilter`; when Isaac VSLAM odometry has short frame gaps, SN15 keeps the last trusted VIO pose available as a bounded zero-order hold on `/sn15_vslam_gate/odometry` and `odom->base_link` TF. The hold is capped by the VSLAM freshness gate, so costmaps keep current transforms during brief camera/VSLAM jitter without declaring stale localization healthy forever.
- Nav2 DenoiseLayer is intended to filter noise-induced obstacle speckles before inflation; SN15 keeps denoise after nvblox and scan obstacle layers.
- Nav2 Collision Monitor is the reactive stop/slow/approach layer for obstacles that appear too late for normal planning/controller response.
- NVIDIA Isaac ROS nvblox remains the primary GPU depth/pose 3D reconstruction source and publishes the local 2D Nav2 costmap slice from OAK depth.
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
