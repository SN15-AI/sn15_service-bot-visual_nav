# SN15 Repository Map

This map reflects the cleaned workspace layout after removing ignored build, log, cache, runtime-output directories, and previous map artifacts. Navigation now expects a fresh map under the `maps/sn15_fresh_nav_map` prefix.

## Top-Level Layout

| Path | Purpose |
| --- | --- |
| `README.md` | Main operator notes and local verification commands. |
| `pyproject.toml` | Python package metadata and CLI entry points for non-ROS modules. |
| `requirements.txt`, `requirements-dev.txt` | Python runtime and test dependencies. |
| `config/sn15_service_bot.yaml` | Robot hardware, camera, mapping, navigation, and safety facts. |
| `src/` | Hardware-independent Python packages for camera, mapping, local navigation, diagnostics, drive bring-up, web teleop, VSLAM helpers, and shadow mode. |
| `ros2_ws/src/` | ROS 2 packages for live robot bringup, Nav2 integration, patrol missions, and RViz plugins. |
| `maps/` | Fresh map workspace. Previous maps were cleared; generate the next navigation map as `maps/sn15_fresh_nav_map`. |
| `isaac_ros_assets/` | Tracked Isaac ROS stereo model assets. |
| `scripts/` | Operator scripts for map saving, endurance navigation, delocalization monitoring, and Isaac ROS installation. |
| `docs/` | Architecture, migration, reliability, and handoff notes. |
| `tests/` | Unit and config-contract tests for Python modules and ROS launch/config files. |

## Runtime Artifacts

These paths are intentionally ignored by git and were removed from the workspace cleanup:

- `data/`, `logs/`, `log/`
- top-level `build/`, `install/`
- `ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`
- Python caches, pytest cache, package egg-info, and local tool caches
- previous contents of `maps/` and `backups_maps/`

The local `.venv/` is still present so verification can run without reinstalling dependencies. It remains ignored by git.

## Python Package Map

| Package | Role |
| --- | --- |
| `sn15_camera` | Dataset recording, replay, validation, DepthAI source handling, and stream metadata. |
| `sn15_mapping` | Depth projection, calibration, pose utilities, visual odometry helpers, and map annotations. |
| `sn15_navigation` | Offline navigation core: occupancy grid, A* planner, pure pursuit controller, safety envelope, and dataset local pipeline. |
| `sn15_vslam` | VSLAM backend helpers, export, and Isaac runner glue. |
| `sn15_drive` | Guarded drive interface, CANalyst transport/probing, readiness checks, limited motion, safety audit, and status queries. |
| `sn15_diagnostics` | System diagnostics for USB, OAK-D, and GPU visibility. |
| `sn15_runtime` | Accelerator/GPU runtime policy helpers. |
| `sn15_shadow` | Read-only live navigation shadow mode. |
| `sn15_web` | FastAPI teleop server and static teleop page. |

Offline local navigation flow:

```text
RecordedDataset
  -> DepthToGridProjector
  -> OccupancyGrid
  -> AStarPlanner
  -> PurePursuitController
  -> SafetyEnvelope
```

Key command:

```bash
env -u PYTHONPATH .venv/bin/python -m sn15_navigation.local_pipeline <dataset_dir> --max-frames 20
```

## ROS 2 Workspace Map

| Package | Role |
| --- | --- |
| `sn15_bringup` | Main live robot launch files, Nav2 config, OAK/VSLAM nodes, safety gates, command mux, drive bridge, mapping helpers, home navigation, and RViz configs. |
| `sn15_patrol` | Patrol mission logic, patrol points, and patrol behavior tree. |
| `sn15_rviz_plugins` | RViz safety/control panel plugin. |

Primary live navigation launch:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install --log-base ros2_ws/log
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_vision_nav.launch.py use_nav2:=true real_drive:=False
```

Live navigation chain:

```text
OAK-D Pro driver
  -> stereo mono converters
  -> Isaac ROS Visual SLAM
  -> sn15_vslam_gate
  -> static map server + sn15_map_odom_anchor
  -> Nav2 planner/controller/BT navigator
  -> sn15_cmd_vel_mux
  -> sn15_safety_gate
  -> sn15_drive_bridge
```

Safety defaults keep `real_drive:=False`. Real drive requires the explicit arm token and drive confirmation handled by the launch/drive bridge.

## Default Navigation Map Prefix

`sn15_vision_nav.launch.py` now defaults to the fresh map prefix:

| File | Used for |
| --- | --- |
| `maps/sn15_fresh_nav_map.yaml` | Static map YAML loaded by Nav2 map server. |
| `maps/sn15_fresh_nav_map.pgm` | Static occupancy image referenced by the YAML. |
| `maps/sn15_fresh_nav_map.posegraph` | Serialized SLAM pose graph from the mapping run. |
| `maps/sn15_fresh_nav_map.map_odom_anchor.json` | Persisted `map -> odom` anchor created/updated before navigation. |
| `maps/sn15_fresh_nav_map.home.json` | Saved home pose for `sn15_home_navigator`. |
| `maps/sn15_fresh_nav_map.current_pose.json` | Latest persisted current pose. |
| `maps/sn15_fresh_nav_map.traversed_path.jsonl` | Persisted path trace. |

Do not start navigation until at least the YAML/PGM map exists and the home/anchor files are saved for the same prefix.

Map/home defaults can be overridden at launch with:

```bash
static_map_yaml:=maps/<map>.yaml
map_odom_anchor_path:=maps/<map>.map_odom_anchor.json
saved_home_path:=maps/<map>.home.json
current_pose_path:=maps/<map>.current_pose.json
traversed_path_path:=maps/<map>.traversed_path.jsonl
```

## Mapping Workflows

Manual OAK mapping:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install --log-base ros2_ws/log
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_mapping.launch.py use_rviz:=true
```

Save a map:

```bash
scripts/save_oak_vision_map maps/sn15_fresh_nav_map
```

Guarded autonomous mapping:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install --log-base ros2_ws/log
source ros2_ws/install/setup.bash
SN15_REPO_ROOT=/home/sn15/code/chinna/sn15-chinna \
ros2 launch sn15_bringup sn15_oak_autonomous_mapping.launch.py \
  coverage_sweep_confirm:=SN15_COVERAGE_SWEEP \
  map_save_prefix:=maps/oak_vision_autonomous_v1 \
  real_drive:=False
```

## Test Map

Focused navigation checks:

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/sn15_bringup:$PWD/ros2_ws/src/sn15_patrol:$PWD/src:${PYTHONPATH:-}"
.venv/bin/python -m unittest \
  tests.test_navigation_core \
  tests.test_local_pipeline \
  tests.test_ros_launch_config \
  tests.test_ros_home_navigator \
  tests.test_ros_safety_gate_core \
  tests.test_ros_cmd_vel_mux_core \
  tests.test_ros_drive_bridge_core
```

Full local test suite:

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/sn15_bringup:$PWD/ros2_ws/src/sn15_patrol:$PWD/src:${PYTHONPATH:-}"
.venv/bin/python -m unittest discover -s tests
```

Live navigation validation should start with `real_drive:=False`, confirm RViz map alignment and `/sn15_map_odom_anchor/state`, then test clicked goals before enabling any real drive mode.
