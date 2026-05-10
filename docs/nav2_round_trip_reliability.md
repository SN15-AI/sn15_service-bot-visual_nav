# Nav2 Round Trip Reliability Notes

## Evidence

- Nav2 `SimpleProgressChecker` only checks translational progress. The installed Humble stack also includes `PoseProgressChecker`, which counts both translation and rotation. That is a better fit for short indoor maneuvers where the robot may need to turn before making positional progress.
- Nav2 `SimpleGoalChecker` enforces both XY and yaw. The installed Humble stack includes `PositionGoalChecker`, which checks XY only. For this service robot round trip, returning to the home position is more important than final yaw during the current validation phase.
- Nav2 Regulated Pure Pursuit exposes approach velocity, lookahead, and rotate-to-heading parameters that should be tuned conservatively for low-speed indoor robots.

## Design Direction

- Use `PoseProgressChecker` so rotation counts as progress during return-leg maneuvering.
- Use `PositionGoalChecker` for short round-trip validation so final orientation does not trap the robot near the home point.
- Generate mission waypoints from the live gated odometry pose at mission start. This avoids stale absolute `(0, 0)` assumptions after previous runs or visual odometry drift.
- Keep speeds conservative and aligned with the safety gate and drive limits.
- Publish the exact generated waypoints in mission state for post-run diagnosis.

## Current Validation Target

The next run should verify:

- Outbound leg still succeeds.
- Return leg targets the measured start pose, not a stale hard-coded origin.
- Progress checker does not abort while the robot is rotating or aligning.
- If return still fails, the recorded generated waypoints and mission feedback should identify whether the blocker is local costmap, obstacle clearing, controller saturation, or visual odometry drift.
