# SN15 Home Navigation Pause State - 2026-05-13 14:34 IST

## Process State

- Requested pause was honored.
- ROS/Nav2/OAK/nvblox/RViz processes were stopped with SIGTERM.
- Verification after stopping found no matching `sn15_vision_nav`, Nav2, OAK, nvblox, or RViz processes still running.

## Last Active Run

- Last run directory recorded in `/tmp/sn15_last_nav2_exploration_run`:
  `/home/sn15/code/sn15-chinna/data/runs/20260513_142914_systematic_home_nav_fix`
- Stack launch used:
  - `use_nav2:=True`
  - `use_rviz:=False`
  - `real_drive:=True`
  - `arm_token:=ARM_SN15_DRIVE`
  - `drive_confirm:=ROAST_COMPATIBLE_MOTION`
  - autonomous/exploration/mapping sweep nodes disabled

## Hardware/Runtime Observations

- OAK-D Pro W came up and published frames.
- DepthAI still reported `USB SPEED: HIGH`, not `SUPER`.
- Isaac ROS Visual SLAM initialized with GPU and IMU fusion enabled.
- nvblox initialized before Nav2 after the launch-order fix.
- Nav2 lifecycle activated successfully after nvblox startup.

## Problem Being Addressed

The Go Home run before the pause struggled with excessive turning/spinning even though the user reported a clear path. Logs showed a coupled control issue:

- `collision_monitor` repeatedly toggled `ForwardSlow`.
- `controller_server` missed the requested 15 Hz loop repeatedly.
- `controller_server` produced TF extrapolation errors while following the path.
- Rotation Shim took over too often for small home-position maneuvers.

This was treated as a systematic Nav2 timing/control/safety tuning issue, not as a one-off obstacle issue.

## Config Changes Made Before Pause

- Local Nav2 costmap was changed to use:
  - `nvblox_layer`
  - `denoise_layer`
  - `inflation_layer`
- Raw OAK projected `/oak/rgbd/scan` obstacle layer was disabled for Nav2 planning.
- `/oak/rgbd/scan` remains in the safety/collision-monitor path.
- nvblox now starts before Nav2 lifecycle activation.
- RViz displays were extended to show:
  - nvblox occupancy
  - local/global costmaps
  - OAK safety depth scan
  - RPP collision projection
  - Nav2 global plan
- Controller tuning changed for the home-position struggle:
  - controller frequency lowered from 15 Hz to 8 Hz
  - controller/costmap/collision-monitor TF tolerance increased to 0.5 s
  - rotation shim threshold widened from 0.35 rad to 0.60 rad
  - rotation shim angular velocity/acceleration softened
  - RPP internal rotate-to-heading disabled so Rotation Shim owns in-place rotation
  - RPP collision projection horizon reduced from 1.0 s to 0.6 s
  - velocity smoother frequency lowered from 20 Hz to 10 Hz
  - velocity smoother odom window increased to 0.3 s
  - ForwardSlow polygon narrowed and its point threshold increased

## Verification Completed

- YAML parse passed for `nav2_params.yaml` and RViz configs.
- `colcon build --packages-select sn15_bringup --symlink-install` passed.
- Fresh launch after the systematic tuning confirmed:
  - `Controller frequency set to 8.0000Hz`
  - local costmap loaded `nvblox_layer`, `denoise_layer`, and `inflation_layer`
  - Nav2 managed nodes became active
  - collision monitor managed node became active

## Known Open Items

- Do not retry autonomous movement until a fresh readiness probe confirms:
  - `map -> base_link` TF is connected and stable
  - VSLAM health is ready
  - local costmap has no occupied cells near the robot footprint
  - nvblox occupancy has no occupied cells near the robot footprint
  - OAK scan forward minimum is plausible for the physical scene
- OAK USB speed should be brought back to SuperSpeed before serious navigation runs.
- The last attempted readiness probe initially saw a transient disconnected TF tree, then `tf2_echo map base_link` succeeded shortly after. Resume by checking TF stability over several seconds, not a single sample.

## Suggested Resume Commands

```bash
source /opt/ros/humble/setup.bash
source /home/sn15/code/sn15-chinna/ros2_ws/install/setup.bash
export SN15_REPO_ROOT=/home/sn15/code/sn15-chinna

RUN_DIR=/home/sn15/code/sn15-chinna/data/runs/$(date +%Y%m%d_%H%M%S)_resume_home_nav
mkdir -p "$RUN_DIR"
printf '%s\n' "$RUN_DIR" > /tmp/sn15_last_nav2_exploration_run

ros2 launch sn15_bringup sn15_vision_nav.launch.py \
  use_nav2:=True use_rviz:=False real_drive:=True \
  arm_token:=ARM_SN15_DRIVE drive_confirm:=ROAST_COMPATIBLE_MOTION \
  enable_exploration_mission:=False enable_round_trip_mission:=False \
  enable_mapping_sweep:=False enable_coverage_sweep:=False \
  enable_run_recorder:=True recorder_output_dir:="$RUN_DIR/blackbox" \
  2>&1 | tee "$RUN_DIR/launch.out"
```

