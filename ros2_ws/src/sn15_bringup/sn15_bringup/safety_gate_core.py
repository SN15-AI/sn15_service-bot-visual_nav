from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SafetyGateConfig:
    watchdog_timeout_s: float = 0.35
    zero_publish_period_s: float = 0.05
    state_publish_period_s: float = 1.0
    max_linear_mps: float = 0.12
    max_reverse_linear_mps: float = 0.0
    max_angular_radps: float = 0.25
    linear_deadband_mps: float = 0.0
    angular_deadband_radps: float = 0.0

    def validate(self) -> None:
        if self.watchdog_timeout_s <= 0.0:
            raise ValueError("watchdog_timeout_s must be positive")
        if self.zero_publish_period_s <= 0.0:
            raise ValueError("zero_publish_period_s must be positive")
        if self.state_publish_period_s <= 0.0:
            raise ValueError("state_publish_period_s must be positive")
        if self.max_linear_mps <= 0.0:
            raise ValueError("max_linear_mps must be positive")
        if self.max_reverse_linear_mps < 0.0:
            raise ValueError("max_reverse_linear_mps must be non-negative")
        if self.max_reverse_linear_mps > self.max_linear_mps:
            raise ValueError("max_reverse_linear_mps must be <= max_linear_mps")
        if self.max_angular_radps <= 0.0:
            raise ValueError("max_angular_radps must be positive")
        if self.linear_deadband_mps < 0.0:
            raise ValueError("linear_deadband_mps must be non-negative")
        if self.angular_deadband_radps < 0.0:
            raise ValueError("angular_deadband_radps must be non-negative")


def clamp_velocity(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def clamp_linear_velocity(value: float, forward_limit: float, reverse_limit: float) -> float:
    return max(-reverse_limit, min(forward_limit, value))


def apply_motion_deadband(linear_x: float, angular_z: float, *, config: SafetyGateConfig) -> tuple[float, float]:
    config.validate()
    if abs(linear_x) < config.linear_deadband_mps:
        linear_x = 0.0
    if linear_x == 0.0 and abs(angular_z) < config.angular_deadband_radps:
        angular_z = 0.0
    return linear_x, angular_z


@dataclass(frozen=True)
class DirectionalDepthSafetyConfig:
    enabled: bool = True
    forward_stop_distance_m: float = 0.46
    forward_half_angle_rad: float = 0.42
    forward_corridor_start_m: float = -0.05
    forward_corridor_stop_m: float = 0.85
    forward_corridor_half_width_m: float = 0.48
    rotation_swept_radius_m: float = 0.40
    min_blocked_points: int = 2
    block_turning_when_front_blocked: bool = True

    def validate(self) -> None:
        if self.forward_stop_distance_m <= 0.0:
            raise ValueError("forward_stop_distance_m must be positive")
        if self.forward_half_angle_rad <= 0.0:
            raise ValueError("forward_half_angle_rad must be positive")
        if self.forward_corridor_stop_m <= self.forward_corridor_start_m:
            raise ValueError("forward_corridor_stop_m must be greater than forward_corridor_start_m")
        if self.forward_corridor_half_width_m <= 0.0:
            raise ValueError("forward_corridor_half_width_m must be positive")
        if self.rotation_swept_radius_m <= 0.0:
            raise ValueError("rotation_swept_radius_m must be positive")
        if self.min_blocked_points < 1:
            raise ValueError("min_blocked_points must be >= 1")


@dataclass(frozen=True)
class DirectionalDepthSafetyState:
    valid_points: int = 0
    blocked_points: int = 0
    min_front_range_m: float | None = None
    corridor_blocked_points: int = 0
    min_corridor_range_m: float | None = None
    rotation_blocked_points: int = 0
    min_rotation_range_m: float | None = None

    @property
    def front_blocked(self) -> bool:
        return self.blocked_points > 0 or self.corridor_blocked_points > 0

    @property
    def rotation_blocked(self) -> bool:
        return self.rotation_blocked_points > 0


@dataclass(frozen=True)
class DirectionalDepthSafetyLatchConfig:
    trigger_consecutive_scans: int = 3
    release_consecutive_scans: int = 6

    def validate(self) -> None:
        if self.trigger_consecutive_scans < 1:
            raise ValueError("trigger_consecutive_scans must be >= 1")
        if self.release_consecutive_scans < 1:
            raise ValueError("release_consecutive_scans must be >= 1")


@dataclass(frozen=True)
class DirectionalDepthSafetyLatchState:
    blocked: bool = False
    trigger_count: int = 0
    release_count: int = 0


@dataclass(frozen=True)
class UltrasonicReading:
    name: str
    range_m: float
    min_range_m: float
    max_range_m: float
    age_s: float


@dataclass(frozen=True)
class UltrasonicSafetyConfig:
    enabled: bool = True
    stop_distance_m: float = 0.45
    front_stop_distance_m: float | None = None
    rear_stop_distance_m: float | None = None
    stale_timeout_s: float = 0.45
    trigger_consecutive_readings: int = 2
    release_consecutive_readings: int = 4
    stale_blocks_forward: bool = False

    def validate(self) -> None:
        if self.stop_distance_m <= 0.0:
            raise ValueError("stop_distance_m must be positive")
        if self.front_stop_distance_m is not None and self.front_stop_distance_m <= 0.0:
            raise ValueError("front_stop_distance_m must be positive")
        if self.rear_stop_distance_m is not None and self.rear_stop_distance_m <= 0.0:
            raise ValueError("rear_stop_distance_m must be positive")
        if self.stale_timeout_s <= 0.0:
            raise ValueError("stale_timeout_s must be positive")
        if self.trigger_consecutive_readings < 1:
            raise ValueError("trigger_consecutive_readings must be >= 1")
        if self.release_consecutive_readings < 1:
            raise ValueError("release_consecutive_readings must be >= 1")


@dataclass(frozen=True)
class UltrasonicSafetyState:
    fresh_sensor_count: int = 0
    stale_sensor_count: int = 0
    blocked_sensor_count: int = 0
    min_range_m: float | None = None
    blocked_sensors: tuple[str, ...] = ()
    stale_sensors: tuple[str, ...] = ()
    blocked: bool = False


@dataclass(frozen=True)
class UltrasonicSafetyLatchState:
    blocked: bool = False
    trigger_count: int = 0
    release_count: int = 0


def ultrasonic_stop_distance_for_sensor(name: str, *, config: UltrasonicSafetyConfig) -> float:
    config.validate()
    normalized = name.lower()
    if "front" in normalized and config.front_stop_distance_m is not None:
        return config.front_stop_distance_m
    if _is_rear_or_side_ultrasonic(normalized) and config.rear_stop_distance_m is not None:
        return config.rear_stop_distance_m
    return config.stop_distance_m


def _is_rear_or_side_ultrasonic(normalized_name: str) -> bool:
    return (
        "back" in normalized_name
        or "rear" in normalized_name
        or normalized_name in {"left", "right"}
        or normalized_name.startswith("side")
    )


def _blocks_left_rotation(normalized_name: str) -> bool:
    return normalized_name in {"left", "middle_back"} or "back_left" in normalized_name


def _blocks_right_rotation(normalized_name: str) -> bool:
    return normalized_name in {"right", "middle_back"} or "back_right" in normalized_name


def update_directional_depth_safety_latch(
    state: DirectionalDepthSafetyLatchState,
    *,
    raw_blocked: bool,
    config: DirectionalDepthSafetyLatchConfig,
) -> DirectionalDepthSafetyLatchState:
    config.validate()
    if raw_blocked:
        trigger_count = state.trigger_count + 1
        blocked = state.blocked or trigger_count >= config.trigger_consecutive_scans
        return DirectionalDepthSafetyLatchState(
            blocked=blocked,
            trigger_count=trigger_count,
            release_count=0,
        )
    release_count = state.release_count + 1
    blocked = state.blocked and release_count < config.release_consecutive_scans
    return DirectionalDepthSafetyLatchState(
        blocked=blocked,
        trigger_count=0,
        release_count=release_count,
    )


def ultrasonic_safety_state(
    readings: list[UltrasonicReading] | tuple[UltrasonicReading, ...],
    *,
    expected_sensor_names: list[str] | tuple[str, ...],
    config: UltrasonicSafetyConfig,
) -> UltrasonicSafetyState:
    config.validate()
    expected = tuple(str(name) for name in expected_sensor_names)
    seen = {reading.name for reading in readings}
    stale = [name for name in expected if name not in seen]
    fresh_ranges: list[float] = []
    blocked: list[str] = []
    for reading in readings:
        if reading.age_s > config.stale_timeout_s:
            stale.append(reading.name)
            continue
        if not math.isfinite(reading.range_m):
            continue
        if reading.range_m < reading.min_range_m or reading.range_m > reading.max_range_m:
            continue
        fresh_ranges.append(reading.range_m)
        if reading.range_m <= ultrasonic_stop_distance_for_sensor(reading.name, config=config):
            blocked.append(reading.name)
    stale = sorted(set(stale))
    raw_blocked = bool(blocked) or (config.stale_blocks_forward and bool(stale))
    return UltrasonicSafetyState(
        fresh_sensor_count=len(fresh_ranges),
        stale_sensor_count=len(stale),
        blocked_sensor_count=len(blocked),
        min_range_m=min(fresh_ranges) if fresh_ranges else None,
        blocked_sensors=tuple(sorted(blocked)),
        stale_sensors=tuple(stale),
        blocked=raw_blocked,
    )


def update_ultrasonic_safety_latch(
    state: UltrasonicSafetyLatchState,
    *,
    raw_blocked: bool,
    config: UltrasonicSafetyConfig,
) -> UltrasonicSafetyLatchState:
    config.validate()
    if raw_blocked:
        trigger_count = state.trigger_count + 1
        blocked = state.blocked or trigger_count >= config.trigger_consecutive_readings
        return UltrasonicSafetyLatchState(blocked=blocked, trigger_count=trigger_count, release_count=0)
    release_count = state.release_count + 1
    blocked = state.blocked and release_count < config.release_consecutive_readings
    return UltrasonicSafetyLatchState(blocked=blocked, trigger_count=0, release_count=release_count)


def apply_ultrasonic_safety(
    linear_x: float,
    angular_z: float,
    *,
    ultrasonic_state: UltrasonicSafetyState | None,
    latched_blocked: bool,
    config: UltrasonicSafetyConfig,
) -> tuple[float, float, bool]:
    config.validate()
    if not config.enabled or ultrasonic_state is None or not latched_blocked:
        return linear_x, angular_z, False
    blocked_sensors = set(ultrasonic_state.blocked_sensors)
    stale_fail_closed = config.stale_blocks_forward and bool(ultrasonic_state.stale_sensors)
    front_blocked = stale_fail_closed or any("front" in name for name in blocked_sensors)
    rear_blocked = any(_is_rear_or_side_ultrasonic(name) for name in blocked_sensors)
    left_rotation_blocked = any(_blocks_left_rotation(name) for name in blocked_sensors)
    right_rotation_blocked = any(_blocks_right_rotation(name) for name in blocked_sensors)
    pure_rotation = abs(linear_x) <= 0.01 and abs(angular_z) > 0.0
    turning_toward_side_obstacle = pure_rotation and (
        (left_rotation_blocked and angular_z > 0.0)
        or (right_rotation_blocked and angular_z < 0.0)
    )
    if linear_x > 0.0 and front_blocked:
        return 0.0, 0.0, True
    if linear_x < 0.0 and rear_blocked:
        return 0.0, 0.0, True
    if turning_toward_side_obstacle:
        return 0.0, 0.0, True
    return linear_x, angular_z, False


def scan_directional_depth_safety_state(
    ranges: list[float] | tuple[float, ...],
    *,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    config: DirectionalDepthSafetyConfig,
) -> DirectionalDepthSafetyState:
    config.validate()
    valid: list[float] = []
    blocked_points = 0
    corridor: list[float] = []
    rotation: list[float] = []
    for index, raw_value in enumerate(ranges):
        if not math.isfinite(raw_value):
            continue
        value = float(raw_value)
        if value < range_min or value > range_max:
            continue
        angle = angle_min + index * angle_increment
        x_m = value * math.cos(angle)
        y_m = value * math.sin(angle)
        if (
            config.forward_corridor_start_m <= x_m <= config.forward_corridor_stop_m
            and abs(y_m) <= config.forward_corridor_half_width_m
        ):
            corridor.append(value)
        if math.hypot(x_m, y_m) <= config.rotation_swept_radius_m:
            rotation.append(value)
        if abs(angle) > config.forward_half_angle_rad:
            continue
        valid.append(value)
        if value <= config.forward_stop_distance_m:
            blocked_points += 1
    if blocked_points < config.min_blocked_points:
        blocked_points = 0
    corridor_blocked_points = len(corridor)
    if corridor_blocked_points < config.min_blocked_points:
        corridor_blocked_points = 0
    rotation_blocked_points = len(rotation)
    if rotation_blocked_points < config.min_blocked_points:
        rotation_blocked_points = 0
    return DirectionalDepthSafetyState(
        valid_points=len(valid),
        blocked_points=blocked_points,
        min_front_range_m=min(valid) if valid else None,
        corridor_blocked_points=corridor_blocked_points,
        min_corridor_range_m=min(corridor) if corridor else None,
        rotation_blocked_points=rotation_blocked_points,
        min_rotation_range_m=min(rotation) if rotation else None,
    )


def apply_directional_depth_safety(
    linear_x: float,
    angular_z: float,
    *,
    depth_state: DirectionalDepthSafetyState | None,
    config: DirectionalDepthSafetyConfig,
    front_blocked_override: bool | None = None,
) -> tuple[float, float, bool]:
    config.validate()
    front_blocked = depth_state.front_blocked if front_blocked_override is None and depth_state is not None else front_blocked_override
    if not config.enabled or depth_state is None or not front_blocked:
        return linear_x, angular_z, False
    moving_forward = linear_x > 0.0
    pure_or_forward_turn = linear_x >= 0.0 and abs(angular_z) > 0.0
    turning_in_rotation_sweep = pure_or_forward_turn and depth_state.rotation_blocked
    if moving_forward or (config.block_turning_when_front_blocked and turning_in_rotation_sweep):
        return 0.0, 0.0, True
    return linear_x, angular_z, False
