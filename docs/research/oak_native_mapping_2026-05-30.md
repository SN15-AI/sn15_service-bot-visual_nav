# OAK-Native Mapping And Localization

Date: 2026-05-30

## Finding

The old lidar-generated occupancy map should not be the production reference map for OAK-only navigation. It can be useful as a temporary operator background, but it is the wrong localization artifact for the current sensor suite.

The current production path should be:

1. OAK-D Pro stereo + IMU publishes images, depth, and IMU.
2. Isaac ROS Visual SLAM publishes continuous `odom -> base_link`.
3. OAK stereo depth is projected to `/oak/rgbd/scan`.
4. `slam_toolbox` consumes `/oak/rgbd/scan` and VSLAM odometry to build the map and publish `map -> odom`.
5. The saved map comes from the OAK mapping session, not from lidar.
6. Nav2 later uses the OAK-derived map and the same OAK-derived scan/localization path.

This keeps the mapping sensor, localization sensor, and navigation sensor consistent.

## Why The Lidar Map Fails Here

The problem is not that lidar maps are mathematically non-metric. A lidar map can be perfectly metric. The problem is that the robot is no longer using the same sensor model that generated the map.

Common mismatch sources:

- Lidar maps represent obstacle boundaries at the lidar scan height. OAK depth projection represents visible surfaces in a camera frustum and height band.
- A 2D lidar has wide planar coverage; the OAK-D Pro front stereo camera has limited forward field of view and cannot see behind/sideways at the same instant.
- Reflective, glass, chair-leg, table-edge, and low-texture objects appear differently to lidar and stereo depth.
- The current `sn15_map_odom_anchor` assumes or manually sets a map pose. That is not relocalization; small physical home errors and yaw errors become persistent global map offsets.
- A static YAML/PGM map alone does not contain the visual landmarks needed by visual relocalization.

## Runtime Modes

### Mapping Mode

Use this mode to create a new map from the OAK camera:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_mapping.launch.py use_rviz:=true
```

Teleoperate slowly. Use overlapping passes and close loops. Do not run the old static map server or `sn15_map_odom_anchor` during this session.

Save the result:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
scripts/save_oak_vision_map maps/oak_vision_restaurant_v1
```

Expected outputs:

- `maps/oak_vision_restaurant_v1.yaml`
- `maps/oak_vision_restaurant_v1.pgm`
- `maps/oak_vision_restaurant_v1.posegraph`

### Guarded Autonomous Mapping Mode

Use this mode only after the OAK mapping stack is publishing stable VSLAM, depth scan, and `slam_toolbox` map output. It drives a bounded coverage sweep through the same safety gate and drive bridge used by the navigation stack.

Dry-run command:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_autonomous_mapping.launch.py \
  coverage_sweep_confirm:=SN15_COVERAGE_SWEEP \
  map_save_prefix:=maps/oak_vision_autonomous_v1 \
  real_drive:=False
```

Real-drive command requires the existing hardware tokens and a human with the physical e-stop:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_autonomous_mapping.launch.py \
  coverage_sweep_confirm:=SN15_COVERAGE_SWEEP \
  map_save_prefix:=maps/oak_vision_autonomous_v1 \
  real_drive:=True \
  arm_token:=ARM_SN15_DRIVE \
  drive_confirm:=ROAST_COMPATIBLE_MOTION
```

Default autonomous limits are intentionally conservative: 0.05 m/s crawl speed, 8 m maximum total travel, 180 s maximum duration, 1 m segments, OAK depth gating, VSLAM health gating, safety-gate filtering, and drive-bridge acknowledgement required when `real_drive:=True`.

### Navigation Mode

After validating the OAK map, point Nav2's `static_map_yaml` to the OAK-generated YAML. The old lidar YAML should not be used for production point goals.

For real deployment, use slam_toolbox localization against the serialized OAK pose graph or a visual global localization workflow, not a saved-home assumption. The map frame authority must be a localization component that recomputes `map -> odom`.

## Acceptance Gates

- OAK runtime USB speed is `SUPER`.
- VSLAM health stays ready while teleoperating, with no repeated image frame-gap warnings.
- `/oak/rgbd/scan` publishes at the expected rate with stable obstacle projections.
- `slam_toolbox` publishes `/map` and `map -> odom`.
- Map loops close without visible wall doubling or rotation.
- A saved OAK map reloads with the robot at home and no manual centimeter-level correction.
- Nav2 can plan to RViz goals on the OAK map with `real_drive:=false`.
- Real-drive testing starts only after the above dry-run gates pass.

## VSLAM Timing Fix

The first OAK mapping tests showed repeated Isaac VSLAM frame-gap warnings. The fix is to reduce image transport overhead in the VSLAM path:

- Keep OAK RGB and pointcloud streams off during mapping.
- Enable DepthAI's synced stereo pair publication and corrected stereo socket order.
- Run the left/right mono converters and Isaac VSLAM node in the same component container, so converted stereo images do not cross extra ROS process boundaries before VSLAM consumes them.

A short smoke test after this change produced zero `Delta between current and previous frame` warnings in the captured launch log.

## Sources

- ROS REP 105 defines the `map -> odom -> base_link` frame authority split: https://ros.org/reps/rep-0105.html
- Nav2 states `slam_toolbox` and AMCL use `LaserScan`, and Nav2 static layers consume maps from SLAM: https://docs.nav2.org/setup_guides/sensors/mapping_localization.html
- Nav2's lidar-free vision navigation guide explicitly separates visual perception, mapping, and localization, and says cuVSLAM can replace lidar SLAM for visual mapping: https://docs.nav2.org/tutorials/docs/using_isaac_perceptor.html
- NVIDIA Isaac ROS nvblox processes depth and pose into 3D reconstruction and Nav2 2D costmaps: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox
- Luxonis DepthAI ROS driver supports OAK stereo/depth/IMU topics and includes RTAB-Map examples when that package is installed: https://docs.luxonis.com/software/ros/depthai-ros/driver/
