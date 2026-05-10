# ROS2 VSLAM Startup Reliability

## Evidence

- ROS 2 launch monitors launched process state through event handlers. `OnProcessExit`
  can emit a launch shutdown event, which is the correct fail-closed behavior when
  a process that owns odometry exits.
- NVIDIA Isaac ROS Visual SLAM is the primary odometry source in this stack. Its
  `VisualSlamNode` uses stereo images plus optional IMU and publishes the
  `odom -> base` estimate through odometry messages. Navigation must not start
  unless this estimate is present and gated.
- Isaac ROS Visual SLAM's image synchronizer requires paired stereo images within
  a configured timestamp threshold. The installed Humble headers document
  `sync_matching_threshold_ms` as the acceptable camera-image timestamp delta,
  and it should stay below half the frame interval.
- DepthAI ROS v3 documents RGBD sync as a sync wrapper controlled by
  `pipeline_gen.i_enable_sync` and `sync.i_sync_threshold`, expressed in
  milliseconds. The last failed run showed RGBD color/depth deltas up to roughly
  54 ms at 15 fps, so the RGBD point cloud sync threshold is set to 60 ms, below
  the 66.7 ms frame period.

## Implementation

- Bringup is now staged:
  1. Start the CAN drive bridge first.
  2. Start OAK-D after the drive startup window.
  3. Start Isaac ROS VSLAM and the VSLAM gate after the OAK-D startup window.
  4. Start Nav2, safety gate, mission, recorder, and RViz after the VSLAM startup
     window.
- The launch now shuts down if the Isaac VSLAM component container exits. This
  prevents Nav2 from remaining active without `odom -> base_link`.
- The launch now runs a CUDA preflight before starting hardware. It rejects
  `nvidia-smi` reset-required states and verifies CUDA driver device
  enumeration through `libcuda`, so a bad GPU state fails before OAK, CAN, or
  Nav2 processes start.
- The OAK-D RGBD sync threshold was raised for the point-cloud stream, while the
  Isaac stereo sync remains strict through `sync_matching_threshold_ms: 8.0`.
- `enable_image_denoising` now matches the installed Isaac ROS Visual SLAM
  parameter name; the stale alias was removed.

## Operating Rule

Physical navigation is still blocked until host checks confirm:

- OAK is SuperSpeed.
- NVIDIA GPU preflight passes.
- Isaac VSLAM status is successful.
- `/sn15_vslam_gate/health` is ready.
- `tf2_echo odom base_link` is finite.
- Nav2 lifecycle nodes are active.
- `/sn15/safe_cmd_vel` is zero before mission start.
