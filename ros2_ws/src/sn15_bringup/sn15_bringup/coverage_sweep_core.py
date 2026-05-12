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
    turn_until_front_clear: bool = True
    min_clear_turn_angle_rad: float = 0.25
    max_turn_duration_s: float = 22.0
    min_turn_progress_duration_s: float = 2.5
    min_turn_progress_yaw_rad: float = 0.08
    min_turn_progress_imu_rad: float = 0.08
    escape_reverse_enabled: bool = True
    escape_after_short_turns: int = 3
    escape_short_forward_distance_m: float = 0.35
    escape_reverse_distance_m: float = 0.35
    escape_reverse_mps: float = 0.035
    escape_reverse_timeout_s: float = 20.0
    max_escape_recovery_cycles: int = 2
    breadcrumb_spacing_m: float = 0.25
    max_breadcrumbs: int = 80
    backtrack_distance_m: float = 0.90
    backtrack_mps: float = 0.035
    backtrack_timeout_s: float = 35.0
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
        if self.min_clear_turn_angle_rad < 0.0 or self.min_clear_turn_angle_rad > self.turn_angle_rad:
            raise ValueError("min_clear_turn_angle_rad must be in [0, turn_angle_rad]")
        if self.max_turn_duration_s <= 0.0:
            raise ValueError("max_turn_duration_s must be positive")
        if self.min_turn_progress_duration_s <= 0.0:
            raise ValueError("min_turn_progress_duration_s must be positive")
        if self.min_turn_progress_yaw_rad <= 0.0:
            raise ValueError("min_turn_progress_yaw_rad must be positive")
        if self.min_turn_progress_imu_rad <= 0.0:
            raise ValueError("min_turn_progress_imu_rad must be positive")
        if self.escape_after_short_turns <= 0:
            raise ValueError("escape_after_short_turns must be positive")
        if self.escape_short_forward_distance_m <= 0.0:
            raise ValueError("escape_short_forward_distance_m must be positive")
        if self.escape_reverse_distance_m <= 0.0 or self.escape_reverse_distance_m > 1.0:
            raise ValueError("escape_reverse_distance_m must be in (0, 1.0]")
        if self.escape_reverse_mps <= 0.0 or self.escape_reverse_mps > 0.06:
            raise ValueError("escape_reverse_mps must be in (0, 0.06]")
        if self.escape_reverse_timeout_s <= 0.0:
            raise ValueError("escape_reverse_timeout_s must be positive")
        if self.max_escape_recovery_cycles <= 0:
            raise ValueError("max_escape_recovery_cycles must be positive")
        if self.breadcrumb_spacing_m <= 0.0:
            raise ValueError("breadcrumb_spacing_m must be positive")
        if self.max_breadcrumbs <= 0:
            raise ValueError("max_breadcrumbs must be positive")
        if self.backtrack_distance_m <= 0.0 or self.backtrack_distance_m > 2.0:
            raise ValueError("backtrack_distance_m must be in (0, 2.0]")
        if self.backtrack_mps <= 0.0 or self.backtrack_mps > 0.06:
            raise ValueError("backtrack_mps must be in (0, 0.06]")
        if self.backtrack_timeout_s <= 0.0:
            raise ValueError("backtrack_timeout_s must be positive")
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
    escape_start: SweepPose | None = None
    escape_started_elapsed_s: float = 0.0
    short_forward_turns: int = 0
    escape_recovery_cycles: int = 0
    breadcrumbs: tuple[SweepPose, ...] = ()
    backtrack_start: SweepPose | None = None
    backtrack_started_elapsed_s: float = 0.0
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


def is_executable_motion(
    linear_mps: float,
    angular_radps: float,
    *,
    linear_deadband_mps: float,
    angular_deadband_radps: float,
) -> bool:
    if linear_deadband_mps < 0.0:
        raise ValueError("linear_deadband_mps must be non-negative")
    if angular_deadband_radps < 0.0:
        raise ValueError("angular_deadband_radps must be non-negative")
    return abs(linear_mps) >= linear_deadband_mps or abs(angular_radps) >= angular_deadband_radps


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
        return CoverageSweepState(**{**state.__dict__, "mode": "done"}), 0.0, 0.0, "duration_cap"

    state = _with_distance(state, pose)
    state = _with_breadcrumb(state, pose, config)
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
        yaw_progress_rad = abs(_normalize_angle(pose.yaw_rad - state.turn_start_yaw_rad))
        if (
            config.turn_until_front_clear
            and yaw_progress_rad >= config.min_clear_turn_angle_rad
            and not _front_is_blocked(clearance, config)
        ):
            next_state = CoverageSweepState(
                **{
                    **state.__dict__,
                    "mode": "forward",
                    "segment_start": pose,
                    "segments_completed": state.segments_completed + 1,
                }
            )
            return next_state, 0.0, 0.0, "front_clear_turn_complete"
        if turn_elapsed_s >= config.min_turn_progress_duration_s:
            imu_progress_rad = (
                max(0.0, float(imu_turn_motion_rad) - state.turn_start_imu_motion_rad)
                if imu_turn_motion_rad is not None
                else 0.0
            )
            if yaw_progress_rad < config.min_turn_progress_yaw_rad:
                if imu_progress_rad >= config.min_turn_progress_imu_rad:
                    return _begin_backtrack(
                        state,
                        pose,
                        elapsed_s,
                        config,
                        "vslam_turn_not_tracking",
                        "VSLAM yaw did not track commanded turn "
                        f"(yaw_progress={yaw_progress_rad:.3f}rad imu_motion={imu_progress_rad:.3f}rad)",
                    )
                return _begin_backtrack(
                    state,
                    pose,
                    elapsed_s,
                    config,
                    "turn_no_progress",
                    "commanded turn made no observed progress "
                    f"(yaw_progress={yaw_progress_rad:.3f}rad imu_motion={imu_progress_rad:.3f}rad)",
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

    if state.mode == "escape_reverse":
        if state.escape_start is None:
            return _fault(state, "escape reverse has no start pose"), 0.0, 0.0, "fault"
        if elapsed_s - state.escape_started_elapsed_s > config.escape_reverse_timeout_s:
            return (
                _fault(state, f"escape reverse timeout after {config.escape_reverse_timeout_s:.1f}s"),
                0.0,
                0.0,
                "escape_reverse_timeout",
            )
        reverse_distance = math.hypot(pose.x_m - state.escape_start.x_m, pose.y_m - state.escape_start.y_m)
        if reverse_distance >= config.escape_reverse_distance_m:
            left = clearance.left_m if clearance.left_m is not None else config.min_turn_clearance_m
            right = clearance.right_m if clearance.right_m is not None else config.min_turn_clearance_m
            if max(left, right) < config.min_turn_clearance_m:
                return (
                    _fault(state, f"no safe post-escape turn sector left={left:.2f}m right={right:.2f}m"),
                    0.0,
                    0.0,
                    "blocked",
                )
            direction = 1 if left >= right else -1
            next_state = CoverageSweepState(
                **{
                    **state.__dict__,
                    "mode": "turn",
                    "target_yaw_rad": _normalize_angle(pose.yaw_rad + direction * config.turn_angle_rad),
                    "turn_started_elapsed_s": elapsed_s,
                    "turn_start_yaw_rad": pose.yaw_rad,
                    "turn_start_imu_motion_rad": float(imu_turn_motion_rad or 0.0),
                    "escape_start": None,
                    "escape_started_elapsed_s": 0.0,
                    "short_forward_turns": 0,
                    "escape_recovery_cycles": state.escape_recovery_cycles + 1,
                }
            )
            return next_state, 0.0, direction * config.angular_radps, "escape_reverse_complete"
        return state, -config.escape_reverse_mps, 0.0, "escape_reverse"

    if state.mode == "backtrack_reverse":
        if state.backtrack_start is None:
            return _fault(state, "backtrack has no start pose"), 0.0, 0.0, "fault"
        if elapsed_s - state.backtrack_started_elapsed_s > config.backtrack_timeout_s:
            return CoverageSweepState(**{**state.__dict__, "mode": "done"}), 0.0, 0.0, "backtrack_timeout"
        backtrack_distance = math.hypot(pose.x_m - state.backtrack_start.x_m, pose.y_m - state.backtrack_start.y_m)
        if backtrack_distance >= config.backtrack_distance_m:
            direction = _clearer_turn_direction(clearance, config)
            if direction == 0:
                return CoverageSweepState(**{**state.__dict__, "mode": "done"}), 0.0, 0.0, "backtrack_complete_no_turn_sector"
            next_state = CoverageSweepState(
                **{
                    **state.__dict__,
                    "mode": "turn",
                    "segment_start": pose,
                    "target_yaw_rad": _normalize_angle(pose.yaw_rad + direction * config.turn_angle_rad),
                    "turn_direction": direction,
                    "turn_started_elapsed_s": elapsed_s,
                    "turn_start_yaw_rad": pose.yaw_rad,
                    "turn_start_imu_motion_rad": float(imu_turn_motion_rad or 0.0),
                    "short_forward_turns": 0,
                    "escape_recovery_cycles": 0,
                    "backtrack_start": None,
                    "backtrack_started_elapsed_s": 0.0,
                }
            )
            return next_state, 0.0, direction * config.angular_radps, "backtrack_complete"
        return state, -config.backtrack_mps, 0.0, "backtrack_reverse"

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
    segment_distance = (
        math.hypot(pose.x_m - state.segment_start.x_m, pose.y_m - state.segment_start.y_m)
        if state.segment_start is not None
        else config.escape_short_forward_distance_m
    )
    short_forward_turns = (
        state.short_forward_turns + 1 if segment_distance < config.escape_short_forward_distance_m else 0
    )
    if (
        config.escape_reverse_enabled
        and state.segments_completed > 0
        and short_forward_turns >= config.escape_after_short_turns
    ):
        if state.escape_recovery_cycles >= config.max_escape_recovery_cycles:
            return _begin_backtrack(
                CoverageSweepState(**{**state.__dict__, "short_forward_turns": short_forward_turns}),
                pose,
                elapsed_s,
                config,
                "local_recovery_limit",
                "local recovery cycles did not produce forward progress",
            )
        next_state = CoverageSweepState(
            **{
                **state.__dict__,
                "mode": "escape_reverse",
                "turn_direction": direction,
                "escape_start": pose,
                "escape_started_elapsed_s": elapsed_s,
                "short_forward_turns": short_forward_turns,
            }
        )
        return next_state, -config.escape_reverse_mps, 0.0, "begin_escape_reverse"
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
            "short_forward_turns": short_forward_turns,
            "escape_recovery_cycles": state.escape_recovery_cycles if short_forward_turns else 0,
        }
    )
    return next_state, 0.0, direction * config.angular_radps, "begin_turn"


def _begin_backtrack(
    state: CoverageSweepState,
    pose: SweepPose,
    elapsed_s: float,
    config: CoverageSweepConfig,
    fallback_reason: str,
    fallback_fault: str,
) -> tuple[CoverageSweepState, float, float, str]:
    if len(state.breadcrumbs) < 2:
        return _fault(state, fallback_fault), 0.0, 0.0, fallback_reason
    next_state = CoverageSweepState(
        **{
            **state.__dict__,
            "mode": "backtrack_reverse",
            "backtrack_start": pose,
            "backtrack_started_elapsed_s": elapsed_s,
            "short_forward_turns": 0,
        }
    )
    return next_state, -config.backtrack_mps, 0.0, "begin_backtrack"


def _clearer_turn_direction(clearance: SectorClearance, config: CoverageSweepConfig) -> int:
    left = clearance.left_m if clearance.left_m is not None else config.min_turn_clearance_m
    right = clearance.right_m if clearance.right_m is not None else config.min_turn_clearance_m
    if max(left, right) < config.min_turn_clearance_m:
        return 0
    return 1 if left >= right else -1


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
    if state.mode in {"turn", "escape_reverse", "backtrack_reverse"}:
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


def _with_breadcrumb(state: CoverageSweepState, pose: SweepPose, config: CoverageSweepConfig) -> CoverageSweepState:
    if state.mode != "forward":
        return state
    if not state.breadcrumbs:
        return CoverageSweepState(**{**state.__dict__, "breadcrumbs": (pose,)})
    latest = state.breadcrumbs[-1]
    if math.hypot(pose.x_m - latest.x_m, pose.y_m - latest.y_m) < config.breadcrumb_spacing_m:
        return state
    breadcrumbs = (*state.breadcrumbs, pose)
    if len(breadcrumbs) > config.max_breadcrumbs:
        breadcrumbs = breadcrumbs[-config.max_breadcrumbs :]
    return CoverageSweepState(**{**state.__dict__, "breadcrumbs": breadcrumbs})


def _fault(state: CoverageSweepState, reason: str) -> CoverageSweepState:
    return CoverageSweepState(**{**state.__dict__, "mode": "fault", "fault": reason})


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle
