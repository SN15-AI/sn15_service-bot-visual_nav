# Vision-Based Indoor Autonomy Stack

Research date: 2026-05-09

This plan targets a restaurant/service-bot operating indoors with an NVIDIA RTX mini-PC and Luxonis OAK-D Pro stereo camera. The design is "vision first": stereo RGB-D, IMU-assisted visual odometry/SLAM, and depth-based obstacle mapping are the primary perception path.

## Authoritative Sources Used

- ROS 2 Kilted/Jazzy docs: ROS 2 is the integration layer for robot applications; Kilted is listed as the latest distro, while Jazzy remains supported. Source: https://docs.ros.org/en/jazzy/index.html
- ROS REP 105: standard mobile robot frame tree is `map -> odom -> base_link`; `odom` is continuous but drifts, `map` is globally corrected and can jump. Source: https://ros.org/reps/rep-0105.html
- ROS 2 QoS docs: sensor streams should usually prefer timely latest data, while services and state transitions need reliable profiles. Source: https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- Luxonis DepthAI ROS docs: DepthAI ROS exposes OAK cameras to ROS 2 Humble, Jazzy, and Kilted; Humble/Jazzy use the v3 package names. Source: https://docs.luxonis.com/software-v3/depthai/ros/
- Luxonis OAK-D Pro docs: OAK-D Pro provides RGB, stereo depth, and onboard AI capability in the OAK-D family. Source: https://docs.luxonis.com/hardware/platform/deploy/oak-d-pro/
- NVIDIA Isaac ROS Visual SLAM docs: visual SLAM corrects odometry drift through landmark graph loop closure. Source: https://nvidia-isaac-ros.github.io/concepts/visual_slam/index.html
- NVIDIA Isaac ROS cuVSLAM docs: cuVSLAM is GPU-accelerated stereo visual-inertial SLAM/odometry. Source: https://nvidia-isaac-ros.github.io/v/release-3.1/concepts/visual_slam/cuvslam/index.html
- NVIDIA Isaac ROS Nvblox docs: nvblox builds GPU TSDF/ESDF maps from depth and pose and outputs costmaps for planning/Nav2. Source: https://nvidia-isaac-ros.github.io/concepts/scene_reconstruction/nvblox/index.html
- Nav2 docs: Nav2 provides behavior-tree navigation, planners, controllers, costmaps, recovery behaviors, and production navigation patterns. Sources: https://nav2.org/, https://docs.nav2.org/behavior_trees/, https://docs.nav2.org/configuration/packages/configuring-costmaps.html
- RTAB-Map official repo/wiki: RTAB-Map supports ROS 2 Humble/Jazzy/Kilted/Rolling binaries and graph-based visual/RGB-D SLAM with loop closure and robust graph optimization. Source: https://github.com/introlab/rtabmap
- ORB-SLAM3 paper: IEEE Transactions on Robotics 2021, stereo/RGB-D/monocular visual and visual-inertial multimap SLAM, DOI 10.1109/TRO.2021.3075644. Source: https://doi.org/10.1109/TRO.2021.3075644
- ISO 3691-4:2023 official overview: driverless industrial trucks/AMRs require verified safety requirements, operating-zone hazard controls, and lifecycle hazard analysis. Source: https://www.iso.org/standard/83545.html
- MassRobotics AMR Interoperability Standard overview: useful for future fleet/state reporting, but explicitly not a navigation or safety system. Source: https://www.massrobotics.org/what-is-the-massrobotics-amr-interoperability-standard/

## Architecture Decision

Production stack should be layered so hardware, perception, navigation, and safety can be tested independently.

1. Hardware acquisition
   - OAK-D Pro RGB, left/right mono, stereo depth, IMU, camera calibration, hardware timestamps.
   - Use DepthAI directly for early bring-up; wrap topics as ROS 2 nodes for runtime.
   - Track camera health: dropped frames, exposure, feature count, stereo confidence/depth valid ratio, IMU sync, temperature, and frame age.

2. Visual state estimation
   - Primary path: stereo visual-inertial odometry/SLAM using OAK-D Pro stereo and IMU.
   - Production candidate to benchmark: NVIDIA cuVSLAM on RTX.
   - Open-source reference/baseline: RTAB-Map RGB-D/stereo SLAM and ORB-SLAM3 stereo visual-inertial.
   - Required output: `odom -> base_link` continuous pose and `map -> odom` loop-closure correction per REP 105.

3. Mapping
   - Local real-time obstacle map from stereo depth images plus pose.
   - Production candidate: nvblox TSDF/ESDF on RTX, sliced to 2D costmap.
   - Repo-owned fallback: 2D occupancy grid and costmap inflation for deterministic tests and low-level planner validation.
   - Restaurant-specific semantic layer later: people, tables/chairs, glass doors, swinging kitchen doors, no-go zones, queue areas.

4. Navigation
   - Global planner over static/semantic 2D map plus dynamic cost layers.
   - Local planner/controller with velocity, acceleration, curvature, and footprint constraints.
   - Behavior executive with explicit states: idle, localize, map, plan, navigate, pause-for-human, recover, dock, fault.
   - Runtime goal API must support table delivery, return-to-dock, kitchen pickup, and operator stop.

5. Safety
   - Software safety envelope is not the full safety case. Production requires independent emergency stop, bumper/contact sensing or validated protective sensing, motor power cut, speed limits, safe boot, watchdog, and ISO 3691-4 aligned risk assessment.
   - Vision failure must command controlled stop, not blind continuation.
   - Minimum runtime safety checks: stale pose, stale depth, excessive localization covariance/drift, path blocked, command age, motor feedback mismatch, obstacle distance braking curve, operator stop.

6. Deployment
   - ROS 2 Kilted is the latest ROS 2 docs line found during research; Jazzy is still supported. For production stability on Ubuntu LTS, choose Jazzy unless DepthAI/Isaac package support forces Kilted on the target image.
   - Containerize GPU stack with pinned CUDA/TensorRT/Isaac ROS/DepthAI versions.
   - Record rosbag2 datasets for every venue and replay them in CI before deploying a navigation change.

## Milestones

1. Repository foundation
   - Deterministic navigation core with unit tests.
   - Robot config schema and calibration placeholders.
   - Data logging conventions.

2. Camera bring-up
   - OAK-D Pro stream capture, calibration load, time sync, health metrics.
   - Dataset recorder for RGB, left/right mono, disparity/depth, and IMU.

3. Offline vision benchmark
   - Replay datasets through RTAB-Map, ORB-SLAM3, and cuVSLAM where installable.
   - Metrics: trajectory repeatability, lost-track events, relocalization time, CPU/GPU load, depth valid ratio, loop-closure correctness.

4. Online mapping
   - Depth-to-local-obstacle projection.
   - Costmap inflation and footprint collision checks.
   - Dynamic obstacle aging for people and moving chairs.

5. Navigation loop
   - A*/Theta*/Hybrid-A* global planner depending on base kinematics.
   - Regulated pure pursuit or DWB-like local controller.
   - Recovery behaviors: stop, wait, replan, rotate-in-place only if footprint is clear, reverse only with rear sensing.

6. Venue deployment
   - Build a map during closed hours.
   - Mark keep-out zones, docking route, slow zones, table approach poses.
   - Shadow mode during service: compute commands without actuating, compare to human teleop.
   - Limited autonomous hours, then production rollout.

## Initial Repo Scope

The first code in this repo implements deterministic, hardware-free navigation primitives. This is intentional: visual SLAM and GPU mapping can be swapped behind interfaces, but planners/controllers/safety gates must be tested continuously without the robot.
