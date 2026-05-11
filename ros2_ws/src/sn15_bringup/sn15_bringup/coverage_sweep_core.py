from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class CoverageSweepConfig:
    segment_distance_m: float = 3.0
    turn_on_segment_distance: bool = False
    linear_mps: float = 0.05
    angular_radps: float = 0.18
    turn_angle_rad: float = math.pi / 2.0
    min_front_clearance_m: float = 0.80
    min_turn_clearance_m: float = 0.45
    min_front_obstacle_bins: int = 5
    min_turn_obstacle_bins: int = 5
    front_half_angle_rad: float = 0.30
    side_min_angle_rad: float = 0.35
    side_max_angle_rad: float = 0.95
    yaw_tolerance_rad: float = 0.06
    max_turn_duration_s: float = 22.0
    min_turn_progress_duration_s: float = 2.5
    min_turn_progress_yaw_rad: float = 0.08
    min_turn_progress_imu_rad: float = 0.08
    max_duration_s: float = 300.0
    max_total_distance_m: float = 18.0
    max_segments: int = 32

    def validate(self) -> None:
        if self.segment_distance_m <= 0.0 or self.segment_distance_m > 10.0:
            raise ValueError("segment_distance_m must be > 0 and <= 10.0")
        if self.linear_mps <= 0.0 or self.linear_mps > 0.10:
            raise ValueError("linear_mps must be > 0 and <= 0.10")
        if self.angular_radps <= 0.0 or self.angular_radps > 0.35:
            raise ValueError("angular_radps must be > 0 and <= 0.35")
        if self.turn_angle_rad <= 0.0 or self.turn_angle_rad > math.pi:
            raise ValueError("turn_angle_rad must be in (0, pi]")
        if self.min_front_clearance_m <= 0.0:
            raise ValueError("min_front_clearance_m must be positive")
        if self.min_turn_clearance_m <= 0.0:
            raise ValueError("min_turn_clearance_m must be positive")
        if self.min_front_obstacle_bins <= 0:
            raise ValueError("min_front_obstacle_bins must be positive")
        if self.min_turn_obstacle_bins <= 0:
            raise ValueError("min_turn_obstacle_bins must be positive")
        if self.front_half_angle_rad <= 0.0 or self.front_half_angle_rad > math.pi / 2.0:
            raise ValueError("front_half_angle_rad must be in (0, pi/2]")
        if not 0.0 <= self.side_min_angle_rad < self.side_max_angle_rad <= math.pi / 2.0:
            raise ValueError("side angle range must be within [0, pi/2]")
        if self.yaw_tolerance_rad <= 0.0:
            raise ValueError("yaw_tolerance_rad must be positive")
        if self.max_turn_duration_s <= 0.0:
            raise ValueError("max_turn_duration_s must be positive")
        if self.min_turn_progress_duration_s <= 0.0:
            raise ValueError("min_turn_progress_duration_s must be positive")
        if self.min_turn_progress_yaw_rad <= 0.0:
            raise ValueError("min_turn_progress_yaw_rad must be positive")
        if self.min_turn_progress_imu_rad <= 0.0:
            raise ValueError("min_turn_progress_imu_rad must be positive")
        if self.max_duration_s <= 0.0:
            raise ValueError("max_duration_s must be positive")
        if self.max_total_distance_m <= 0.0:
            raise ValueError("max_total_distance_m must be positive")
        if self.max_segments <= 0:
            raise ValueError("max_segments must be positive")


@dataclass(frozen=True)
class SweepPose:
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class CoverageSweepState:
    mode: str = "init"
    home: SweepPose | None = None
    segment_start: SweepPose | None = None
    target_yaw_rad: float = 0.0
    turn_direction: int = 1
    turn_started_elapsed_s: float = 0.0
    turn_start_yaw_rad: float = 0.0
    turn_start_imu_motion_rad: float = 0.0
    segments_completed: int = 0
    total_distance_m: float = 0.0
    turn_distance_m: float = 0.0
    last_x_m: float | None = None
    last_y_m: float | None = None
    fault: str = ""


@dataclass(frozen=True)
class SectorClearance:
    front_m: float | None
    left_m: float | None
    right_m: float | None
    observed_min_m: float | None
    front_bin_count: int = 0
    left_bin_count: int = 0
    right_bin_count: int = 0
    observed_bin_count: int = 0
    front_blocked_bin_count: int = 0
    turn_blocked_bin_count: int = 0


def scan_sector_clearance(
    ranges: list[float] | tuple[float, ...],
    *,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    config: CoverageSweepConfig,
) -> SectorClearance:
    front: list[float] = []
    left: list[float] = []
    right: list[float] = []
    observed: list[float] = []
    for index, value in enumerate(ranges):
        if not math.isfinite(value) or value < range_min or value > range_max:
            continue
        value = float(value)
        angle = angle_min + index * angle_increment
        observed.append(value)
        if abs(angle) <= config.front_half_angle_rad:
            front.append(value)
        elif config.side_min_angle_rad <= angle <= config.side_max_angle_rad:
            left.append(value)
        elif -config.side_max_angle_rad <= angle <= -config.side_min_angle_rad:
            right.append(value)
    return SectorClearance(
        front_m=_robust_sector_range(front),
        left_m=_robust_sector_range(left),
        right_m=_robust_sector_range(right),
        observed_min_m=_robust_sector_range(observed),
        front_bin_count=len(front),
        left_bin_count=len(left),
        right_bin_count=len(right),
        observed_bin_count=len(observed),
        front_blocked_bin_count=sum(1 for value in front if value < config.min_front_clearance_m),
        turn_blocked_bin_count=sum(1 for value in observed if value < config.min_turn_clearance_m),
    )


def is_fail_closed_stop_scan(
    ranges: list[float] | tuple[float, ...],
    *,
    range_min: float,
    epsilon: float = 1.0e-4,
) -> bool:
    if not ranges:
        return False
    return all(math.isfinite(value) and abs(float(value) - range_min) <= epsilon for value in ranges)


def update_coverage_sweep(
    state: CoverageSweepState,
    *,
    pose: SweepPose,
    clearance: SectorClearance,
    elapsed_s: float,
    config: CoverageSweepConfig,
    imu_turn_motion_rad: float | None = None,
) -> tuple[CoverageSweepState, float, float, str]:
    config.validate()
    if state.fault or state.mode == "done":
        return state, 0.0, 0.0, "done"
    if elapsed_s > config.max_duration_s:
        return _fault(state, f"max duration {config.max_duration_s:.1f}s exceeded"), 0.0, 0.0, "timeout"

    state = _with_distance(state, pose)
    if state.total_distance_m >= config.max_total_distance_m:
        return CoverageSweepState(**{**state.__dict__, "mode": "done"}), 0.0, 0.0, "distance_cap"
    if state.segments_completed >= config.max_segments:
        return CoverageSweepState(**{**state.__dict__, "mode": "done"}), 0.0, 0.0, "segment_cap"

    if state.mode == "init":
        state = CoverageSweepState(
            mode="forward",
            home=pose,
            segment_start=pose,
            target_yaw_rad=pose.yaw_rad,
            last_x_m=pose.x_m,
            last_y_m=pose.y_m,
        )

    if state.mode == "forward":
        if _front_is_blocked(clearance, config):
            return _begin_turn(state, pose, clearance, elapsed_s, config, imu_turn_motion_rad=imu_turn_motion_rad)
        assert state.segment_start is not None
        segment_distance = math.hypot(pose.x_m - state.segment_start.x_m, pose.y_m - state.segment_start.y_m)
        if config.turn_on_segment_distance and segment_distance >= config.segment_distance_m:
            return _begin_turn(state, pose, clearance, elapsed_s, config, imu_turn_motion_rad=imu_turn_motion_rad)
        return state, config.linear_mps, 0.0, "forward"

    if state.mode == "turn":
        if elapsed_s - state.turn_started_elapsed_s > config.max_turn_duration_s:
            return _fault(state, f"turn timeout after {config.max_turn_duration_s:.1f}s"), 0.0, 0.0, "turn_timeout"
        if _turn_is_blocked(clearance, config):
            return _fault(state, f"turn clearance {clearance.observed_min_m:.2f}m below {config.min_turn_clearance_m:.2f}m"), 0.0, 0.0, "blocked"
        error = _normalize_angle(state.target_yaw_rad - pose.yaw_rad)
        turn_elapsed_s = elapsed_s - state.turn_started_elapsed_s
        if turn_elapsed_s >= config.min_turn_progress_duration_s:
            yaw_progress_rad = abs(_normalize_angle(pose.yaw_rad - state.turn_start_yaw_rad))
            imu_progress_rad = (
                max(0.0, float(imu_turn_motion_rad) - state.turn_start_imu_motion_rad)
                if imu_turn_motion_rad is not None
                else 0.0
            )
            if yaw_progress_rad < config.min_turn_progress_yaw_rad:
                if imu_progress_rad >= config.min_turn_progress_imu_rad:
                    return (
                        _fault(
                            state,
                            "VSLAM yaw did not track commanded turn "
                            f"(yaw_progress={yaw_progress_rad:.3f}rad imu_motion={imu_progress_rad:.3f}rad)",
                        ),
                        0.0,
                        0.0,
                        "vslam_turn_not_tracking",
                    )
                return (
                    _fault(
                        state,
                        "commanded turn made no observed progress "
                        f"(yaw_progress={yaw_progress_rad:.3f}rad imu_motion={imu_progress_rad:.3f}rad)",
                    ),
                    0.0,
                    0.0,
                    "turn_no_progress",
                )
        if abs(error) <= config.yaw_tolerance_rad:
            next_state = CoverageSweepState(
                **{
                    **state.__dict__,
                    "mode": "forward",
                    "segment_start": pose,
                    "segments_completed": state.segments_completed + 1,
                }
            )
            return next_state, 0.0, 0.0, "turn_complete"
        angular = config.angular_radps if error > 0.0 else -config.angular_radps
        return state, 0.0, angular, "turning"

    return _fault(state, f"unsupported mode {state.mode}"), 0.0, 0.0, "fault"


def _begin_turn(
    state: CoverageSweepState,
    pose: SweepPose,
    clearance: SectorClearance,
    elapsed_s: float,
    config: CoverageSweepConfig,
    imu_turn_motion_rad: float | None = None,
) -> tuple[CoverageSweepState, float, float, str]:
    left = clearance.left_m if clearance.left_m is not None else config.min_turn_clearance_m
    right = clearance.right_m if clearance.right_m is not None else config.min_turn_clearance_m
    if max(left, right) < config.min_turn_clearance_m:
        return _fault(state, f"no safe turn sector left={left:.2f}m right={right:.2f}m"), 0.0, 0.0, "blocked"
    direction = 1 if left >= right else -1
    target_yaw = _normalize_angle(pose.yaw_rad + direction * config.turn_angle_rad)
    next_state = CoverageSweepState(
        **{
            **state.__dict__,
            "mode": "turn",
            "target_yaw_rad": target_yaw,
            "turn_direction": direction,
            "turn_started_elapsed_s": elapsed_s,
            "turn_start_yaw_rad": pose.yaw_rad,
            "turn_start_imu_motion_rad": float(imu_turn_motion_rad or 0.0),
        }
    )
    return next_state, 0.0, direction * config.angular_radps, "begin_turn"


def _front_is_blocked(clearance: SectorClearance, config: CoverageSweepConfig) -> bool:
    return (
        clearance.front_m is not None
        and clearance.front_m < config.min_front_clearance_m
        and clearance.front_blocked_bin_count >= config.min_front_obstacle_bins
    )


def _turn_is_blocked(clearance: SectorClearance, config: CoverageSweepConfig) -> bool:
    return (
        clearance.observed_min_m is not None
        and clearance.observed_min_m < config.min_turn_clearance_m
        and clearance.turn_blocked_bin_count >= config.min_turn_obstacle_bins
    )


def _robust_sector_range(values: list[float]) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(0.10 * (len(ordered) - 1))))
    return ordered[index]


def _with_distance(state: CoverageSweepState, pose: SweepPose) -> CoverageSweepState:
    if state.last_x_m is None or state.last_y_m is None:
        return CoverageSweepState(**{**state.__dict__, "last_x_m": pose.x_m, "last_y_m": pose.y_m})
    step = math.hypot(pose.x_m - state.last_x_m, pose.y_m - state.last_y_m)
    if state.mode == "turn":
        return CoverageSweepState(
            **{
                **state.__dict__,
                "turn_distance_m": state.turn_distance_m + step,
                "last_x_m": pose.x_m,
                "last_y_m": pose.y_m,
            }
        )
    return CoverageSweepState(
        **{
            **state.__dict__,
            "total_distance_m": state.total_distance_m + step,
            "last_x_m": pose.x_m,
            "last_y_m": pose.y_m,
        }
    )


def _fault(state: CoverageSweepState, reason: str) -> CoverageSweepState:
    return CoverageSweepState(**{**state.__dict__, "mode": "fault", "fault": reason})


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle
