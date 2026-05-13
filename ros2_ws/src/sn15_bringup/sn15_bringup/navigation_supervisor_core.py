from __future__ import annotations

from dataclasses import dataclass
from time import monotonic


@dataclass(frozen=True)
class NavigationSupervisorConfig:
    vslam_health_timeout_s: float = 1.0
    perception_timeout_s: float = 0.75
    costmap_timeout_s: float = 1.5
    require_costmap: bool = True
    estop_on_unready_after_ready: bool = False

    def validate(self) -> None:
        if self.vslam_health_timeout_s <= 0.0:
            raise ValueError("vslam_health_timeout_s must be positive")
        if self.perception_timeout_s <= 0.0:
            raise ValueError("perception_timeout_s must be positive")
        if self.costmap_timeout_s <= 0.0:
            raise ValueError("costmap_timeout_s must be positive")


@dataclass(frozen=True)
class NavigationSupervisorInputs:
    now_s: float
    vslam_health_wall_s: float | None = None
    vslam_ready: bool = False
    vslam_reason: str = "no VSLAM health received"
    perception_wall_s: float | None = None
    costmap_wall_s: float | None = None


@dataclass(frozen=True)
class NavigationSupervisorDecision:
    ready: bool
    should_estop: bool
    reason: str
    vslam_age_s: float | None
    perception_age_s: float | None
    costmap_age_s: float | None


class NavigationSupervisorState:
    def __init__(self, config: NavigationSupervisorConfig) -> None:
        config.validate()
        self.config = config
        self.ever_ready = False

    def evaluate(self, inputs: NavigationSupervisorInputs) -> NavigationSupervisorDecision:
        vslam_age_s = _age(inputs.now_s, inputs.vslam_health_wall_s)
        perception_age_s = _age(inputs.now_s, inputs.perception_wall_s)
        costmap_age_s = _age(inputs.now_s, inputs.costmap_wall_s)
        ready = True
        reasons: list[str] = []

        if inputs.vslam_health_wall_s is None:
            ready = False
            reasons.append("VSLAM gate has not published health")
        elif vslam_age_s is not None and vslam_age_s > self.config.vslam_health_timeout_s:
            ready = False
            reasons.append(f"VSLAM gate health is stale: {vslam_age_s:.3f}s")
        elif not inputs.vslam_ready:
            ready = False
            reasons.append(f"VSLAM gate is not ready: {inputs.vslam_reason}")

        if inputs.perception_wall_s is None:
            ready = False
            reasons.append("OAK navigation perception has not published")
        elif perception_age_s is not None and perception_age_s > self.config.perception_timeout_s:
            ready = False
            reasons.append(f"OAK navigation perception is stale: {perception_age_s:.3f}s")

        if self.config.require_costmap:
            if inputs.costmap_wall_s is None:
                ready = False
                reasons.append("Nav2 global costmap has not published")
            elif costmap_age_s is not None and costmap_age_s > self.config.costmap_timeout_s:
                ready = False
                reasons.append(f"Nav2 global costmap is stale: {costmap_age_s:.3f}s")

        should_estop = False
        if ready:
            self.ever_ready = True
        elif self.config.estop_on_unready_after_ready and self.ever_ready:
            should_estop = True

        return NavigationSupervisorDecision(
            ready=ready,
            should_estop=should_estop,
            reason="ready" if ready else "; ".join(reasons),
            vslam_age_s=vslam_age_s,
            perception_age_s=perception_age_s,
            costmap_age_s=costmap_age_s,
        )


def _age(now_s: float, timestamp_s: float | None) -> float | None:
    if timestamp_s is None:
        return None
    return max(0.0, now_s - timestamp_s)
