from __future__ import annotations

from dataclasses import dataclass
from math import ceil, cos, floor, sin


MISSION_CONFIRM = "SN15_NAV2_ROUND_TRIP"


@dataclass(frozen=True)
class Pose2DGoal:
    x_m: float
    y_m: float
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class Costmap2D:
    width: int
    height: int
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    data: tuple[int, ...]

    def validate(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("costmap width and height must be positive")
        if self.resolution_m <= 0.0:
            raise ValueError("costmap resolution_m must be positive")
        if len(self.data) != self.width * self.height:
            raise ValueError("costmap data length must match width * height")


@dataclass(frozen=True)
class RectangularFootprint:
    half_length_m: float = 0.275
    half_width_m: float = 0.210
    padding_m: float = 0.0

    def validate(self) -> None:
        if self.half_length_m <= 0.0:
            raise ValueError("footprint half_length_m must be positive")
        if self.half_width_m <= 0.0:
            raise ValueError("footprint half_width_m must be positive")
        if self.padding_m < 0.0:
            raise ValueError("footprint padding_m must be non-negative")

    @property
    def padded_half_length_m(self) -> float:
        return self.half_length_m + self.padding_m

    @property
    def padded_half_width_m(self) -> float:
        return self.half_width_m + self.padding_m


@dataclass(frozen=True)
class FootprintBlockage:
    costmap_index: int
    travel_m: float
    pose: Pose2DGoal
    cell_x: int | None
    cell_y: int | None
    cell_value: int | None
    cell_world_x_m: float | None
    cell_world_y_m: float | None
    longitudinal_m: float | None
    lateral_m: float | None
    reason: str


@dataclass(frozen=True)
class CorridorDistanceEvaluation:
    distance_m: float
    clear: bool
    failures: tuple[FootprintBlockage, ...] = ()


@dataclass(frozen=True)
class CorridorClearanceReport:
    desired_distance_m: float
    min_distance_m: float
    selected_goal: Pose2DGoal | None
    evaluations: tuple[CorridorDistanceEvaluation, ...]


@dataclass(frozen=True)
class RoundTripMissionConfig:
    enabled: bool = False
    mission_confirm: str = ""
    frame_id: str = "map"
    home: Pose2DGoal = Pose2DGoal(0.0, 0.0, 0.0)
    goal: Pose2DGoal = Pose2DGoal(0.5, 0.0, 0.0)
    action_server: str = "navigate_to_pose"
    server_timeout_s: float = 5.0
    auto_start: bool = False
    auto_start_delay_s: float = 3.0
    require_vslam_ready: bool = True
    vslam_health_timeout_s: float = 2.0
    use_current_pose_as_home: bool = True
    current_pose_timeout_s: float = 1.0
    require_costmap_goal_clear: bool = True
    costmap_timeout_s: float = 1.0
    costmap_goal_sample_radius_m: float = 0.15
    min_forward_goal_distance_m: float = 0.20
    forward_goal_search_step_m: float = 0.05
    lethal_cost_threshold: int = 253
    allow_unknown_costmap_goal: bool = False
    footprint_half_length_m: float = 0.275
    footprint_half_width_m: float = 0.210
    footprint_padding_m: float = 0.02
    corridor_check_step_m: float = 0.05

    def validate(self) -> None:
        if self.enabled and self.mission_confirm != MISSION_CONFIRM:
            raise ValueError("enabled round-trip mission requires mission_confirm=SN15_NAV2_ROUND_TRIP")
        if not self.frame_id:
            raise ValueError("frame_id must not be empty")
        if self.server_timeout_s <= 0.0:
            raise ValueError("server_timeout_s must be positive")
        if self.auto_start_delay_s < 0.0:
            raise ValueError("auto_start_delay_s must be non-negative")
        if self.vslam_health_timeout_s <= 0.0:
            raise ValueError("vslam_health_timeout_s must be positive")
        if self.current_pose_timeout_s <= 0.0:
            raise ValueError("current_pose_timeout_s must be positive")
        if self.costmap_timeout_s <= 0.0:
            raise ValueError("costmap_timeout_s must be positive")
        if self.costmap_goal_sample_radius_m < 0.0:
            raise ValueError("costmap_goal_sample_radius_m must be non-negative")
        if self.min_forward_goal_distance_m < 0.0:
            raise ValueError("min_forward_goal_distance_m must be non-negative")
        if self.forward_goal_search_step_m <= 0.0:
            raise ValueError("forward_goal_search_step_m must be positive")
        if not 0 <= self.lethal_cost_threshold <= 255:
            raise ValueError("lethal_cost_threshold must be in [0, 255]")
        RectangularFootprint(
            half_length_m=self.footprint_half_length_m,
            half_width_m=self.footprint_half_width_m,
            padding_m=self.footprint_padding_m,
        ).validate()
        if self.corridor_check_step_m <= 0.0:
            raise ValueError("corridor_check_step_m must be positive")


def yaw_to_quaternion_z_w(yaw_rad: float) -> tuple[float, float]:
    return sin(yaw_rad / 2.0), cos(yaw_rad / 2.0)


def mission_waypoints(config: RoundTripMissionConfig) -> tuple[Pose2DGoal, Pose2DGoal]:
    config.validate()
    return config.goal, config.home


def relative_round_trip_waypoints(home: Pose2DGoal, distance_m: float) -> tuple[Pose2DGoal, Pose2DGoal]:
    goal = Pose2DGoal(
        home.x_m + distance_m * cos(home.yaw_rad),
        home.y_m + distance_m * sin(home.yaw_rad),
        home.yaw_rad,
    )
    return goal, home


def is_costmap_pose_clear(
    costmap: Costmap2D,
    pose: Pose2DGoal,
    sample_radius_m: float,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> bool:
    costmap.validate()
    if sample_radius_m < 0.0:
        raise ValueError("sample_radius_m must be non-negative")
    center = _world_to_map(costmap, pose.x_m, pose.y_m)
    if center is None:
        return False
    radius_cells = max(0, int(sample_radius_m / costmap.resolution_m))
    center_x, center_y = center
    for my in range(center_y - radius_cells, center_y + radius_cells + 1):
        for mx in range(center_x - radius_cells, center_x + radius_cells + 1):
            if (mx - center_x) ** 2 + (my - center_y) ** 2 > radius_cells**2:
                continue
            if not _costmap_cell_clear(costmap, mx, my, lethal_cost_threshold, allow_unknown):
                return False
    return True


def select_clear_forward_goal(
    costmap: Costmap2D,
    home: Pose2DGoal,
    desired_distance_m: float,
    min_distance_m: float,
    search_step_m: float,
    sample_radius_m: float,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> Pose2DGoal | None:
    if desired_distance_m < 0.0:
        raise ValueError("desired_distance_m must be non-negative")
    if min_distance_m < 0.0:
        raise ValueError("min_distance_m must be non-negative")
    if search_step_m <= 0.0:
        raise ValueError("search_step_m must be positive")
    distance_m = desired_distance_m
    while distance_m + 1e-9 >= min_distance_m:
        candidate = Pose2DGoal(
            home.x_m + distance_m * cos(home.yaw_rad),
            home.y_m + distance_m * sin(home.yaw_rad),
            home.yaw_rad,
        )
        if is_costmap_pose_clear(costmap, candidate, sample_radius_m, lethal_cost_threshold, allow_unknown):
            return candidate
        distance_m -= search_step_m
    return None


def select_corridor_clear_forward_goal(
    costmaps: tuple[Costmap2D, ...],
    home: Pose2DGoal,
    desired_distance_m: float,
    min_distance_m: float,
    search_step_m: float,
    corridor_step_m: float,
    footprint: RectangularFootprint,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> Pose2DGoal | None:
    if not costmaps:
        raise ValueError("at least one costmap is required")
    if desired_distance_m < 0.0:
        raise ValueError("desired_distance_m must be non-negative")
    if min_distance_m < 0.0:
        raise ValueError("min_distance_m must be non-negative")
    if search_step_m <= 0.0:
        raise ValueError("search_step_m must be positive")
    if corridor_step_m <= 0.0:
        raise ValueError("corridor_step_m must be positive")
    footprint.validate()
    for costmap in costmaps:
        costmap.validate()
    distance_m = desired_distance_m
    while distance_m + 1e-9 >= min_distance_m:
        candidate = Pose2DGoal(
            home.x_m + distance_m * cos(home.yaw_rad),
            home.y_m + distance_m * sin(home.yaw_rad),
            home.yaw_rad,
        )
        if all(
            is_forward_corridor_clear(
                costmap,
                home,
                distance_m,
                corridor_step_m,
                footprint,
                lethal_cost_threshold,
                allow_unknown,
            )
            for costmap in costmaps
        ):
            return candidate
        distance_m -= search_step_m
    return None


def explain_corridor_clearance(
    costmaps: tuple[Costmap2D, ...],
    home: Pose2DGoal,
    desired_distance_m: float,
    min_distance_m: float,
    search_step_m: float,
    corridor_step_m: float,
    footprint: RectangularFootprint,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> CorridorClearanceReport:
    if not costmaps:
        raise ValueError("at least one costmap is required")
    if desired_distance_m < 0.0:
        raise ValueError("desired_distance_m must be non-negative")
    if min_distance_m < 0.0:
        raise ValueError("min_distance_m must be non-negative")
    if search_step_m <= 0.0:
        raise ValueError("search_step_m must be positive")
    if corridor_step_m <= 0.0:
        raise ValueError("corridor_step_m must be positive")
    footprint.validate()
    for costmap in costmaps:
        costmap.validate()

    evaluations: list[CorridorDistanceEvaluation] = []
    selected_goal: Pose2DGoal | None = None
    distance_m = desired_distance_m
    while distance_m + 1e-9 >= min_distance_m:
        candidate = Pose2DGoal(
            home.x_m + distance_m * cos(home.yaw_rad),
            home.y_m + distance_m * sin(home.yaw_rad),
            home.yaw_rad,
        )
        failures: list[FootprintBlockage] = []
        for costmap_index, costmap in enumerate(costmaps):
            failure = first_forward_corridor_blockage(
                costmap,
                costmap_index,
                home,
                distance_m,
                corridor_step_m,
                footprint,
                lethal_cost_threshold,
                allow_unknown,
            )
            if failure is not None:
                failures.append(failure)
        clear = not failures
        evaluations.append(CorridorDistanceEvaluation(distance_m=distance_m, clear=clear, failures=tuple(failures)))
        if clear:
            selected_goal = candidate
            break
        distance_m -= search_step_m

    return CorridorClearanceReport(
        desired_distance_m=desired_distance_m,
        min_distance_m=min_distance_m,
        selected_goal=selected_goal,
        evaluations=tuple(evaluations),
    )


def is_forward_corridor_clear(
    costmap: Costmap2D,
    home: Pose2DGoal,
    distance_m: float,
    corridor_step_m: float,
    footprint: RectangularFootprint,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> bool:
    if distance_m < 0.0:
        raise ValueError("distance_m must be non-negative")
    if corridor_step_m <= 0.0:
        raise ValueError("corridor_step_m must be positive")
    steps = max(1, int(ceil(distance_m / corridor_step_m)))
    for step in range(1, steps + 1):
        travel_m = min(distance_m, step * corridor_step_m)
        pose = Pose2DGoal(
            home.x_m + travel_m * cos(home.yaw_rad),
            home.y_m + travel_m * sin(home.yaw_rad),
            home.yaw_rad,
        )
        if not is_footprint_pose_clear(costmap, pose, footprint, lethal_cost_threshold, allow_unknown):
            return False
    return True


def first_forward_corridor_blockage(
    costmap: Costmap2D,
    costmap_index: int,
    home: Pose2DGoal,
    distance_m: float,
    corridor_step_m: float,
    footprint: RectangularFootprint,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> FootprintBlockage | None:
    if distance_m < 0.0:
        raise ValueError("distance_m must be non-negative")
    if corridor_step_m <= 0.0:
        raise ValueError("corridor_step_m must be positive")
    steps = max(1, int(ceil(distance_m / corridor_step_m)))
    for step in range(1, steps + 1):
        travel_m = min(distance_m, step * corridor_step_m)
        pose = Pose2DGoal(
            home.x_m + travel_m * cos(home.yaw_rad),
            home.y_m + travel_m * sin(home.yaw_rad),
            home.yaw_rad,
        )
        failure = first_footprint_pose_blockage(
            costmap,
            costmap_index,
            pose,
            travel_m,
            footprint,
            lethal_cost_threshold,
            allow_unknown,
        )
        if failure is not None:
            return failure
    return None


def is_footprint_pose_clear(
    costmap: Costmap2D,
    pose: Pose2DGoal,
    footprint: RectangularFootprint,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> bool:
    costmap.validate()
    footprint.validate()
    cos_yaw = cos(pose.yaw_rad)
    sin_yaw = sin(pose.yaw_rad)
    cell_half_diagonal_m = (2.0**0.5) * costmap.resolution_m * 0.5
    conservative_half_length_m = footprint.padded_half_length_m + cell_half_diagonal_m
    conservative_half_width_m = footprint.padded_half_width_m + cell_half_diagonal_m
    radius_m = (conservative_half_length_m**2 + conservative_half_width_m**2) ** 0.5
    center = _world_to_map(costmap, pose.x_m, pose.y_m)
    if center is None:
        return False
    radius_cells = int(ceil(radius_m / costmap.resolution_m))
    center_x, center_y = center
    for my in range(center_y - radius_cells, center_y + radius_cells + 1):
        for mx in range(center_x - radius_cells, center_x + radius_cells + 1):
            world = _map_to_world(costmap, mx, my)
            if world is None:
                return False
            dx = world[0] - pose.x_m
            dy = world[1] - pose.y_m
            longitudinal_m = cos_yaw * dx + sin_yaw * dy
            lateral_m = -sin_yaw * dx + cos_yaw * dy
            if abs(longitudinal_m) <= conservative_half_length_m and abs(lateral_m) <= conservative_half_width_m:
                if not _costmap_cell_clear(costmap, mx, my, lethal_cost_threshold, allow_unknown):
                    return False
    return True


def first_footprint_pose_blockage(
    costmap: Costmap2D,
    costmap_index: int,
    pose: Pose2DGoal,
    travel_m: float,
    footprint: RectangularFootprint,
    lethal_cost_threshold: int,
    allow_unknown: bool,
) -> FootprintBlockage | None:
    costmap.validate()
    footprint.validate()
    cos_yaw = cos(pose.yaw_rad)
    sin_yaw = sin(pose.yaw_rad)
    cell_half_diagonal_m = (2.0**0.5) * costmap.resolution_m * 0.5
    conservative_half_length_m = footprint.padded_half_length_m + cell_half_diagonal_m
    conservative_half_width_m = footprint.padded_half_width_m + cell_half_diagonal_m
    radius_m = (conservative_half_length_m**2 + conservative_half_width_m**2) ** 0.5
    center = _world_to_map(costmap, pose.x_m, pose.y_m)
    if center is None:
        return FootprintBlockage(
            costmap_index=costmap_index,
            travel_m=travel_m,
            pose=pose,
            cell_x=None,
            cell_y=None,
            cell_value=None,
            cell_world_x_m=None,
            cell_world_y_m=None,
            longitudinal_m=None,
            lateral_m=None,
            reason="footprint center is outside costmap",
        )
    radius_cells = int(ceil(radius_m / costmap.resolution_m))
    center_x, center_y = center
    for my in range(center_y - radius_cells, center_y + radius_cells + 1):
        for mx in range(center_x - radius_cells, center_x + radius_cells + 1):
            world = _map_to_world(costmap, mx, my)
            if world is None:
                return FootprintBlockage(
                    costmap_index=costmap_index,
                    travel_m=travel_m,
                    pose=pose,
                    cell_x=mx,
                    cell_y=my,
                    cell_value=None,
                    cell_world_x_m=None,
                    cell_world_y_m=None,
                    longitudinal_m=None,
                    lateral_m=None,
                    reason="footprint extends outside costmap",
                )
            dx = world[0] - pose.x_m
            dy = world[1] - pose.y_m
            longitudinal_m = cos_yaw * dx + sin_yaw * dy
            lateral_m = -sin_yaw * dx + cos_yaw * dy
            if abs(longitudinal_m) <= conservative_half_length_m and abs(lateral_m) <= conservative_half_width_m:
                value = int(costmap.data[my * costmap.width + mx])
                if value < 0 and not allow_unknown:
                    return FootprintBlockage(
                        costmap_index=costmap_index,
                        travel_m=travel_m,
                        pose=pose,
                        cell_x=mx,
                        cell_y=my,
                        cell_value=value,
                        cell_world_x_m=world[0],
                        cell_world_y_m=world[1],
                        longitudinal_m=longitudinal_m,
                        lateral_m=lateral_m,
                        reason="unknown cell inside footprint",
                    )
                if value >= lethal_cost_threshold:
                    return FootprintBlockage(
                        costmap_index=costmap_index,
                        travel_m=travel_m,
                        pose=pose,
                        cell_x=mx,
                        cell_y=my,
                        cell_value=value,
                        cell_world_x_m=world[0],
                        cell_world_y_m=world[1],
                        longitudinal_m=longitudinal_m,
                        lateral_m=lateral_m,
                        reason="lethal or inflated cell inside footprint",
                    )
    return None


def _world_to_map(costmap: Costmap2D, x_m: float, y_m: float) -> tuple[int, int] | None:
    mx = floor((x_m - costmap.origin_x_m) / costmap.resolution_m)
    my = floor((y_m - costmap.origin_y_m) / costmap.resolution_m)
    if mx < 0 or my < 0 or mx >= costmap.width or my >= costmap.height:
        return None
    return int(mx), int(my)


def _map_to_world(costmap: Costmap2D, mx: int, my: int) -> tuple[float, float] | None:
    if mx < 0 or my < 0 or mx >= costmap.width or my >= costmap.height:
        return None
    return (
        costmap.origin_x_m + (float(mx) + 0.5) * costmap.resolution_m,
        costmap.origin_y_m + (float(my) + 0.5) * costmap.resolution_m,
    )


def _costmap_cell_clear(costmap: Costmap2D, mx: int, my: int, lethal_cost_threshold: int, allow_unknown: bool) -> bool:
    if mx < 0 or my < 0 or mx >= costmap.width or my >= costmap.height:
        return False
    value = int(costmap.data[my * costmap.width + mx])
    if value < 0:
        return allow_unknown
    return value < lethal_cost_threshold
