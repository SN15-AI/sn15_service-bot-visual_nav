# Vision-Only Production Autonomy Audit

Date: 2026-05-24

Target robot: SN15 indoor service bot, NVIDIA RTX mini-PC, Luxonis OAK-D Pro/OAK-D Pro W stereo camera, differential drive through guarded CAN bridge.

## Executive Finding

The repository is already aligned with a credible production architecture for vision-first indoor navigation: OAK-D stereo/IMU acquisition, Isaac ROS cuVSLAM, nvblox depth mapping, Nav2 behavior-tree navigation, static-map anchoring, collision monitoring, and a gated drive bridge. It is not yet ready for unattended restaurant production because live bring-up shows the OAK running at USB HIGH instead of USB SuperSpeed, causing visual-SLAM frame gaps. A point-click map goal can be supported by the current architecture, but only after the camera transport, localization/relocalization workflow, map lifecycle, and safety case are hardened.

## Authoritative Sources

- ROS REP 105 defines the mobile robot frame convention used here: `map -> odom -> base_link`; `odom` is continuous but drifting, while `map` is globally corrected and can jump: https://ros.org/reps/rep-0105.html
- ROS 2 QoS documentation supports using sensor-data QoS for live camera/depth topics where fresh data matters more than old queued samples: https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- Luxonis DepthAI ROS documentation is the correct ROS 2 integration path for OAK cameras: https://docs.luxonis.com/software-v3/depthai/ros/
- Luxonis OAK-D Pro documentation confirms the camera class provides RGB, stereo depth, IR/projector capability, and onboard vision hardware: https://docs.luxonis.com/hardware/platform/deploy/oak-d-pro/
- NVIDIA Isaac ROS Visual SLAM/cuVSLAM is the right primary VIO candidate for RTX stereo visual-inertial odometry: https://nvidia-isaac-ros.github.io/concepts/visual_slam/index.html and https://nvidia-isaac-ros.github.io/v/release-3.1/concepts/visual_slam/cuvslam/index.html
- NVIDIA Isaac ROS nvblox is the right GPU depth-to-TSDF/ESDF mapping component and has Nav2 costmap integration: https://nvidia-isaac-ros.github.io/concepts/scene_reconstruction/nvblox/index.html
- Nav2 is the correct production navigation framework for behavior-tree navigation, planners, controllers, recoveries, costmaps, docking, and lifecycle management: https://docs.nav2.org/
- Nav2 Regulated Pure Pursuit is a suitable conservative local controller for low-speed indoor service robots: https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html
- RTAB-Map remains a strong benchmark/baseline for RGB-D/stereo graph SLAM with loop closure: https://github.com/introlab/rtabmap
- ORB-SLAM3 remains an important academic/reference benchmark for visual and visual-inertial SLAM: https://doi.org/10.1109/TRO.2021.3075644
- ISO 3691-4 is the relevant safety standard family for driverless industrial trucks/AMRs and should drive the safety case even if the navigation stack is vision-only: https://www.iso.org/standard/83545.html

## Repository Stack Assessment

Observed stack:

- `ros2_ws/src/sn15_bringup/launch/sn15_vision_nav.launch.py` starts OAK-D, image conversion, Isaac ROS Visual SLAM, VSLAM gate, depth obstacle scan, nvblox, Nav2, static map server, map/odom anchor, navigation supervisor, safety gate, drive bridge, missions, RViz helpers, and recording.
- `ros2_ws/src/sn15_bringup/config/isaac_vslam.yaml` configures stereo VIO with IMU fusion, `odom` and `map` frames, ground constraint in odometry, and external map/odom handling.
- `ros2_ws/src/sn15_bringup/config/sn15_nvblox.yaml` configures GPU TSDF/ESDF mapping from depth with a 2D ESDF slice for costmaps.
- `ros2_ws/src/sn15_bringup/config/nav2_params.yaml` uses static global map, nvblox local costmap layer, SmacPlanner2D, rotation shim plus Regulated Pure Pursuit, velocity smoothing, and collision monitor.
- `src/sn15_navigation`, `src/sn15_mapping`, and `src/sn15_shadow` provide deterministic Python navigation, depth projection, and non-actuating shadow-mode validation.
- `src/sn15_drive` and `sn15_bringup/drive_bridge*` keep real actuation behind explicit gates. The current safe default is non-actuating/null drive.

This is a sound shape for pure vision navigation: stereo VIO gives continuous pose, map anchoring gives `map -> odom`, depth mapping gives local obstacle awareness, and Nav2 accepts clicked `map` goals.

## Bring-Up Evidence From This Machine

Commands run:

```bash
env -u PYTHONPATH python3 -m sn15_diagnostics.system
bash -lc 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && python3 -m pytest -q'
env -u PYTHONPATH python3 -m sn15_shadow.runner --duration 8 --warmup 2 --fps 10 --sample-stride 6 --resolution-m 0.10 --goal-forward-m 2.5 --min-processed-frames 5 --max-processing-ms 300
timeout 65s bash -lc 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && ros2 launch sn15_bringup sn15_vision_nav.launch.py use_nav2:=true real_drive:=false use_rviz:=false enable_round_trip_mission:=false enable_exploration_mission:=false enable_mapping_sweep:=false enable_coverage_sweep:=false enable_ultrasonic_serial_bridge:=false require_cuda:=true'
```

Results:

- Diagnostics passed USB visibility, DepthAI visibility, NVIDIA GPU visibility, and CUDA Python visibility.
- GPU: NVIDIA GeForce RTX 3070 Laptop GPU, 8192 MiB.
- OAK device detected as OAK-D-PRO-W, MXID `194430101169771300`.
- Tests: `347 passed in 4.10s` when run inside the sourced ROS Jazzy workspace.
- Shadow mode processed live OAK depth without actuation: `frames_seen=52`, `frames_processed=44`, `ok_frames=36`, `avg_processing_ms=146.3`, `max_processing_ms=191.1`, `min_nearest_obstacle_m=1.43`.
- Non-actuating ROS launch with `use_nav2:=true` reached active Nav2 lifecycle state: controller, planner, BT navigator, velocity smoother, collision monitor, docking server, nvblox, static map server, depth scan projector, VSLAM gate, map/odom anchor, safety gate, and null drive bridge all came up.

Historical runtime issue:

- OAK runtime USB speed reported `HIGH`, and `sn15_oak_usb_monitor` repeatedly reported below required USB SuperSpeed.
- cuVSLAM repeatedly warned about frame deltas above the configured 75 ms threshold, commonly 133-333 ms and sometimes higher.
- This was a production blocker during the initial audit. After hardware SuperSpeed is confirmed, the remaining production focus shifts to path execution, local obstacle recovery, VSLAM health, and repeatable map localization. Vision-only navigation is only as good as timestamped image/depth/IMU regularity.

## Pure Vision Navigation Architecture

The production architecture should stay layered:

1. OAK-D stereo/IMU acquisition with calibration, thermal, exposure, dropped-frame, USB-speed, timestamp, and depth-validity health checks.
2. Stereo visual-inertial odometry from cuVSLAM as the primary `odom -> base_link` source.
3. Persistent map localization or map anchoring for `map -> odom`, with explicit relocalization/initial-pose handling after boot.
4. Stereo depth and/or ESS depth into nvblox for local 3D/2D obstacle mapping.
5. Static 2D global map plus keepout zones for clicked `map` goals.
6. Nav2 planner/controller/collision monitor for point-goal navigation.
7. A separate safety shell that stops on stale pose, stale depth, lost VSLAM, command timeout, blocked path, USB degradation, and operator E-stop.

## 2026-05-24 Live Navigation Finding

Live real-drive testing showed a specific failure mode: Nav2 could compute a valid global path from the current pose to saved home, but the local execution aborted when the robot started near and facing a pillar. This is not a map-planning failure. It is a local execution/recovery problem caused by conservative behavior-tree recovery, guarded footprint/costmap inflation, and OAK depth safety correctly refusing risky immediate motion.

The production fix is to keep Nav2 as the path planner, but add a bounded staging layer in the home-navigation orchestration:

1. Before long go-home navigation, call Nav2 `ComputePathToPose` using the current robot pose and saved home.
2. Select a short intermediate waypoint, currently 0.70 m along Nav2's own global path, only when the final goal is at least 1.20 m away and enough path remains.
3. Send that staged waypoint with the normal goal checker so the robot first moves into clearer corridor geometry.
4. After the staged waypoint succeeds, automatically queue the final saved-home goal with the precise home goal checker.
5. If staging planning fails or the path is too short, fall back to the final goal instead of inventing unsafe recovery motion.

This matches the Nav2 design model: global planning computes the route, local controllers follow feasible path segments, costmaps and collision monitoring enforce obstacle safety, and higher-level behavior trees/orchestrators choose recovery structure. It is also appropriate for pure vision because the local obstacle evidence still comes from OAK stereo depth / nvblox / projected depth scan, not lidar.

## Gaps Before Restaurant Deployment

- Fix OAK USB SuperSpeed. Do not expand autonomous driving while runtime OAK speed is `HIGH`.
- Validate camera calibration and frame transforms. The config file has camera mount height/pitch values that differ from the launch extrinsics, so the physical mount should be measured and made single-source.
- Establish a map-building and relocalization workflow. The repo has a static map and saved home anchor, but production needs repeatable venue mapping, initial localization, recovery after lost localization, and map versioning.
- Benchmark cuVSLAM against recorded restaurant datasets and at least one baseline such as RTAB-Map. Metrics should include lost-track events, relocalization latency, drift per meter, loop-closure correctness, and pose jumps.
- Harden clicked-goal validation. Reject goals in occupied/unknown/keepout cells, reject unreachable goals before dispatch, and surface planner/costmap reasons to the operator.
- Add a production blackbox recorder. Every autonomous run should record camera health, VSLAM status, TF, depth scan, costmaps, Nav2 feedback, commands, safety-state transitions, and motor bridge state.
- Resolve pure-vision policy versus ultrasonic code. The launch disables the ultrasonic bridge in my run, but safety parameters still include ultrasonic fields. For a strict vision-only product, those should be disabled by launch defaults or documented as optional non-navigation safety redundancy.
- Complete an ISO 3691-4-style risk assessment. Pure vision can be the navigation sensor suite, but production safety still needs independent E-stop, watchdogs, controlled stop behavior, and documented validation.

## Immediate Engineering Plan

1. Fix physical USB path: SuperSpeed cable, port, hub avoidance, power stability, and Linux USB enumeration. Acceptance: OAK runtime reports SuperSpeed/5000 Mbps for 30 minutes, with no VSLAM frame-gap burst above threshold during stationary and slow-motion tests.
2. Record a controlled OAK dataset: static scene, slow straight motion, slow rotation, table/chair corridor, people crossing, low-light restaurant lighting, reflective/glass surfaces.
3. Run offline replay metrics before real autonomous motion. Reject any stack change that increases lost-track events, stale-depth events, or command latency.
4. Enable Nav2 point goals only with `real_drive:=false` first, then with wheel lock/dry run, then limited-motion gates.
5. Use RViz clicked goals against the static map only after map/odom anchor is initialized and `sn15_navigation_supervisor` is ready.
6. For real motion, start with `0.05-0.08 m/s`, short goals under 0.5 m, no public service traffic, and a human at E-stop.

## Production Acceptance Gates

- Camera: SuperSpeed, no sustained frame gaps, depth valid ratio above threshold in target lighting, calibrated stereo/IMU.
- VSLAM: no lost track over representative routes; bounded drift; controlled stop on health loss; no unvalidated pose jumps.
- Mapping: local obstacle layer updates at target rate; tables/chairs/people create stable blocking costs; clear freespace decays correctly.
- Planning: clicked goals are validated, reachable, and resolved to safe final poses near tables/dock/kitchen.
- Control: velocity, acceleration, curvature, and footprint constraints match the physical robot; no controller saturation in normal routes.
- Safety: stale pose/depth/command/USB failures stop the robot; E-stop and motor power cut are tested; audit logs are complete.
- Operations: venue maps are versioned, keepouts are reviewed, datasets replay in CI, and every release has a rollback path.
