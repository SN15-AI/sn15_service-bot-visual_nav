import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.vslam_gate_core import VSLAM_SUCCESS, VslamGateConfig, VslamGateState
from sn15_bringup.mission_core import Pose2DGoal, relative_round_trip_waypoints


def odom_msg(x=0.0, y=0.0, qz=0.0, qw=1.0, frame="odom", child="base_link", stamp_s=10):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(sec=stamp_s, nanosec=0)),
        child_frame_id=child,
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=qz, w=qw),
            )
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            )
        ),
    )


class VslamGateCoreTests(TestCase):
    def test_rejects_non_success_status(self) -> None:
        state = VslamGateState(VslamGateConfig(required_consecutive_valid=1))

        decision = state.evaluate(odom_msg(), now_ros_s=10.1, now_wall_s=1.0)

        self.assertFalse(decision.valid)
        self.assertIn("status", decision.reason)

    def test_rejects_nan_pose(self) -> None:
        state = VslamGateState(VslamGateConfig(required_consecutive_valid=1))
        state.update_status(VSLAM_SUCCESS)

        decision = state.evaluate(odom_msg(x=math.nan), now_ros_s=10.1, now_wall_s=1.0)

        self.assertFalse(decision.valid)
        self.assertIn("non-finite", decision.reason)

    def test_requires_consecutive_valid_messages_before_ready(self) -> None:
        state = VslamGateState(VslamGateConfig(required_consecutive_valid=2))
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(), now_ros_s=10.1, now_wall_s=1.0)
        second = state.evaluate(odom_msg(x=0.01, stamp_s=11), now_ros_s=11.1, now_wall_s=1.1)

        self.assertTrue(first.valid)
        self.assertFalse(first.ready)
        self.assertTrue(second.valid)
        self.assertTrue(second.ready)

    def test_rejects_bad_quaternion_norm(self) -> None:
        state = VslamGateState(VslamGateConfig(required_consecutive_valid=1))
        state.update_status(VSLAM_SUCCESS)

        decision = state.evaluate(odom_msg(qw=0.1), now_ros_s=10.1, now_wall_s=1.0)

        self.assertFalse(decision.valid)
        self.assertIn("quaternion", decision.reason)

    def test_rejects_implausible_position_jump(self) -> None:
        state = VslamGateState(VslamGateConfig(required_consecutive_valid=1, max_valid_position_jump_m=0.35))
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(x=0.0, stamp_s=10), now_ros_s=10.1, now_wall_s=1.0)
        jump = state.evaluate(odom_msg(x=12.0, stamp_s=11), now_ros_s=11.1, now_wall_s=2.0)

        self.assertTrue(first.ready)
        self.assertFalse(jump.valid)
        self.assertTrue(jump.ready)
        self.assertIn("position jump", jump.reason)

    def test_reseeds_after_persistent_odometry_reset(self) -> None:
        state = VslamGateState(
            VslamGateConfig(
                required_consecutive_valid=2,
                max_valid_position_jump_m=0.35,
                reseed_after_invalid_s=2.0,
            )
        )
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(x=0.0, stamp_s=10), now_ros_s=10.1, now_wall_s=1.0)
        second = state.evaluate(odom_msg(x=0.01, stamp_s=11), now_ros_s=11.1, now_wall_s=2.0)
        jump = state.evaluate(odom_msg(x=12.0, stamp_s=12), now_ros_s=12.1, now_wall_s=2.5)
        reseeded = state.evaluate(odom_msg(x=12.0, stamp_s=13), now_ros_s=13.1, now_wall_s=4.1)

        self.assertFalse(first.ready)
        self.assertTrue(second.ready)
        self.assertFalse(jump.valid)
        self.assertTrue(reseeded.valid)
        self.assertFalse(reseeded.ready)
        self.assertIn("reseeded", reseeded.reason)

    def test_can_disable_automatic_reseed_after_persistent_odometry_reset(self) -> None:
        state = VslamGateState(
            VslamGateConfig(
                required_consecutive_valid=2,
                max_valid_position_jump_m=0.35,
                reseed_after_invalid_s=2.0,
                allow_automatic_reseed=False,
            )
        )
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(x=0.0, stamp_s=10), now_ros_s=10.1, now_wall_s=1.0)
        second = state.evaluate(odom_msg(x=0.01, stamp_s=11), now_ros_s=11.1, now_wall_s=2.0)
        jump = state.evaluate(odom_msg(x=12.0, stamp_s=12), now_ros_s=12.1, now_wall_s=2.5)
        persistent_reset = state.evaluate(odom_msg(x=12.0, stamp_s=13), now_ros_s=13.1, now_wall_s=4.1)

        self.assertFalse(first.ready)
        self.assertTrue(second.ready)
        self.assertFalse(jump.valid)
        self.assertFalse(persistent_reset.valid)
        self.assertTrue(persistent_reset.ready)
        self.assertIn("automatic reseed disabled", persistent_reset.reason)

    def test_rejects_implausible_linear_speed(self) -> None:
        state = VslamGateState(
            VslamGateConfig(
                required_consecutive_valid=1,
                max_valid_position_jump_m=10.0,
                max_valid_linear_speed_mps=0.75,
            )
        )
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(x=0.0, stamp_s=10), now_ros_s=10.1, now_wall_s=1.0)
        fast = state.evaluate(odom_msg(x=1.0, stamp_s=11), now_ros_s=11.1, now_wall_s=2.0)

        self.assertTrue(first.ready)
        self.assertFalse(fast.valid)
        self.assertTrue(fast.ready)
        self.assertIn("linear speed", fast.reason)

    def test_rejects_implausible_distance_from_start(self) -> None:
        state = VslamGateState(
            VslamGateConfig(
                required_consecutive_valid=1,
                max_valid_position_jump_m=20.0,
                max_valid_linear_speed_mps=20.0,
                max_distance_from_start_m=5.0,
            )
        )
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(x=0.0, stamp_s=10), now_ros_s=10.1, now_wall_s=1.0)
        far = state.evaluate(odom_msg(x=6.0, stamp_s=11), now_ros_s=11.1, now_wall_s=2.0)

        self.assertTrue(first.ready)
        self.assertFalse(far.valid)
        self.assertTrue(far.ready)
        self.assertIn("distance from start", far.reason)

    def test_transient_outlier_does_not_reset_consecutive_valid_pose_history(self) -> None:
        state = VslamGateState(
            VslamGateConfig(
                required_consecutive_valid=2,
                max_valid_position_jump_m=10.0,
                max_valid_linear_speed_mps=0.75,
            )
        )
        state.update_status(VSLAM_SUCCESS)

        first = state.evaluate(odom_msg(x=0.0, stamp_s=10), now_ros_s=10.1, now_wall_s=1.0)
        second = state.evaluate(odom_msg(x=0.01, stamp_s=11), now_ros_s=11.1, now_wall_s=2.0)
        fast = state.evaluate(odom_msg(x=1.00, stamp_s=12), now_ros_s=12.1, now_wall_s=3.0)
        recovered = state.evaluate(odom_msg(x=0.02, stamp_s=13), now_ros_s=13.1, now_wall_s=4.0)

        self.assertFalse(first.ready)
        self.assertTrue(second.ready)
        self.assertFalse(fast.valid)
        self.assertTrue(fast.ready)
        self.assertTrue(recovered.valid)
        self.assertTrue(recovered.ready)

    def test_relative_round_trip_waypoints_follow_current_heading(self) -> None:
        goal, home = relative_round_trip_waypoints(Pose2DGoal(1.0, 2.0, math.pi / 2.0), 0.5)

        self.assertAlmostEqual(goal.x_m, 1.0)
        self.assertAlmostEqual(goal.y_m, 2.5)
        self.assertAlmostEqual(goal.yaw_rad, math.pi / 2.0)
        self.assertEqual(home, Pose2DGoal(1.0, 2.0, math.pi / 2.0))
