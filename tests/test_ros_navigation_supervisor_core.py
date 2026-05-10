from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.navigation_supervisor_core import (
    NavigationSupervisorConfig,
    NavigationSupervisorInputs,
    NavigationSupervisorState,
)


class NavigationSupervisorCoreTests(TestCase):
    def test_rejects_invalid_timeouts(self) -> None:
        with self.assertRaisesRegex(ValueError, "vslam_health_timeout_s"):
            NavigationSupervisorConfig(vslam_health_timeout_s=0.0).validate()
        with self.assertRaisesRegex(ValueError, "perception_timeout_s"):
            NavigationSupervisorConfig(perception_timeout_s=0.0).validate()
        with self.assertRaisesRegex(ValueError, "costmap_timeout_s"):
            NavigationSupervisorConfig(costmap_timeout_s=0.0).validate()

    def test_ready_when_vslam_perception_and_costmap_are_fresh(self) -> None:
        state = NavigationSupervisorState(NavigationSupervisorConfig())

        decision = state.evaluate(
            NavigationSupervisorInputs(
                now_s=10.0,
                vslam_health_wall_s=9.8,
                vslam_ready=True,
                vslam_reason="valid",
                perception_wall_s=9.9,
                costmap_wall_s=9.7,
            )
        )

        self.assertTrue(decision.ready)
        self.assertFalse(decision.should_estop)
        self.assertTrue(state.ever_ready)

    def test_stale_perception_after_ready_keeps_requesting_estop(self) -> None:
        state = NavigationSupervisorState(NavigationSupervisorConfig())
        state.evaluate(
            NavigationSupervisorInputs(
                now_s=10.0,
                vslam_health_wall_s=9.9,
                vslam_ready=True,
                perception_wall_s=9.9,
                costmap_wall_s=9.9,
            )
        )

        first_bad = state.evaluate(
            NavigationSupervisorInputs(
                now_s=12.0,
                vslam_health_wall_s=11.9,
                vslam_ready=True,
                perception_wall_s=10.0,
                costmap_wall_s=11.9,
            )
        )
        second_bad = state.evaluate(
            NavigationSupervisorInputs(
                now_s=12.2,
                vslam_health_wall_s=12.1,
                vslam_ready=True,
                perception_wall_s=10.0,
                costmap_wall_s=12.1,
            )
        )

        self.assertFalse(first_bad.ready)
        self.assertTrue(first_bad.should_estop)
        self.assertTrue(second_bad.should_estop)
