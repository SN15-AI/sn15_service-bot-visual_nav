from pathlib import Path
import sys
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.blocked_forward_recovery_core import (
    BlockedForwardRecoveryConfig,
    choose_turn_direction,
    recovery_decision,
    safety_state_blocks_forward,
)
from sn15_bringup.cmd_vel_mux_core import CmdVelMuxConfig, TimedTwist, select_cmd_vel


class CmdVelMuxCoreTests(TestCase):
    def test_manual_nonzero_has_priority_over_recovery_and_nav(self) -> None:
        cfg = CmdVelMuxConfig(source_timeout_s=0.5)

        selected = select_cmd_vel(
            manual=TimedTwist(0.0, 0.16, 1.0),
            recovery=TimedTwist(0.0, -0.18, 1.0),
            nav=TimedTwist(0.08, 0.0, 1.0),
            now_s=1.1,
            config=cfg,
        )

        self.assertEqual(selected.source, "manual")
        self.assertEqual(selected.angular_z_radps, 0.16)

    def test_manual_zero_does_not_mask_fresh_nav(self) -> None:
        cfg = CmdVelMuxConfig(source_timeout_s=0.5)

        selected = select_cmd_vel(
            manual=TimedTwist(0.0, 0.0, 1.0),
            recovery=None,
            nav=TimedTwist(0.08, 0.0, 1.0),
            now_s=1.1,
            config=cfg,
        )

        self.assertEqual(selected.source, "nav")
        self.assertEqual(selected.linear_x_mps, 0.08)

    def test_recovery_has_priority_over_nav(self) -> None:
        cfg = CmdVelMuxConfig(source_timeout_s=0.5)

        selected = select_cmd_vel(
            manual=None,
            recovery=TimedTwist(0.0, -0.18, 1.0),
            nav=TimedTwist(0.08, 0.0, 1.0),
            now_s=1.1,
            config=cfg,
        )

        self.assertEqual(selected.source, "recovery")
        self.assertEqual(selected.angular_z_radps, -0.18)

    def test_stale_sources_select_zero(self) -> None:
        cfg = CmdVelMuxConfig(source_timeout_s=0.5)

        selected = select_cmd_vel(
            manual=TimedTwist(0.0, 0.16, 1.0),
            recovery=None,
            nav=TimedTwist(0.08, 0.0, 1.0),
            now_s=2.0,
            config=cfg,
        )

        self.assertEqual(selected.source, "zero")


class BlockedForwardRecoveryCoreTests(TestCase):
    def test_safety_state_blocks_only_forward_blocked_commands(self) -> None:
        self.assertTrue(safety_state_blocks_forward({"state": "directional_depth_blocked", "raw_linear_x": 0.08}))
        self.assertFalse(safety_state_blocks_forward({"state": "directional_depth_blocked", "raw_linear_x": 0.0}))
        self.assertFalse(safety_state_blocks_forward({"state": "forwarded", "raw_linear_x": 0.08}))

    def test_recovery_triggers_bounded_backup_when_forward_is_blocked(self) -> None:
        cfg = BlockedForwardRecoveryConfig(backup_speed_mps=0.04)

        decision = recovery_decision(
            nav_linear_x_mps=0.08,
            nav_age_s=0.1,
            safety_blocked=True,
            recovery_started_s=0.0,
            recovery_active_until_s=0.0,
            last_recovery_end_s=-10.0,
            now_s=1.0,
            turn_direction=-1,
            config=cfg,
            blocked_duration_s=5.0,
        )

        self.assertTrue(decision.active)
        self.assertEqual(decision.linear_x_mps, -0.04)
        self.assertEqual(decision.angular_z_radps, 0.0)

    def test_recovery_triggers_when_collision_monitor_holds_forward_nav(self) -> None:
        cfg = BlockedForwardRecoveryConfig(backup_speed_mps=0.04)

        decision = recovery_decision(
            nav_linear_x_mps=0.08,
            nav_age_s=0.1,
            safety_blocked=False,
            recovery_started_s=0.0,
            recovery_active_until_s=0.0,
            last_recovery_end_s=-10.0,
            now_s=1.0,
            turn_direction=1,
            config=cfg,
            blocked_output_linear_x_mps=0.0,
            blocked_duration_s=5.0,
        )

        self.assertTrue(decision.active)
        self.assertEqual(decision.linear_x_mps, -0.04)
        self.assertEqual(decision.reason, "triggered")

    def test_recovery_waits_for_persistent_block_before_backup(self) -> None:
        cfg = BlockedForwardRecoveryConfig(blocked_trigger_duration_s=5.0, backup_speed_mps=0.04)

        decision = recovery_decision(
            nav_linear_x_mps=0.08,
            nav_age_s=0.1,
            safety_blocked=True,
            recovery_started_s=0.0,
            recovery_active_until_s=0.0,
            last_recovery_end_s=-10.0,
            now_s=1.0,
            turn_direction=1,
            config=cfg,
            blocked_duration_s=4.9,
        )

        self.assertFalse(decision.active)
        self.assertEqual(decision.linear_x_mps, 0.0)
        self.assertEqual(decision.reason, "waiting_for_persistent_block")

    def test_recovery_does_not_trigger_for_stale_or_clear_nav(self) -> None:
        cfg = BlockedForwardRecoveryConfig(source_timeout_s=0.5)

        self.assertFalse(
            recovery_decision(
                nav_linear_x_mps=0.08,
                nav_age_s=0.6,
                safety_blocked=True,
                recovery_started_s=0.0,
                recovery_active_until_s=0.0,
                last_recovery_end_s=-10.0,
                now_s=1.0,
                turn_direction=1,
                config=cfg,
                blocked_duration_s=5.0,
            ).active
        )
        self.assertFalse(
            recovery_decision(
                nav_linear_x_mps=0.08,
                nav_age_s=0.1,
                safety_blocked=False,
                recovery_started_s=0.0,
                recovery_active_until_s=0.0,
                last_recovery_end_s=-10.0,
                now_s=1.0,
                turn_direction=1,
                config=cfg,
            ).active
        )

    def test_recovery_respects_cooldown_after_backup(self) -> None:
        cfg = BlockedForwardRecoveryConfig(cooldown_s=0.3)

        decision = recovery_decision(
            nav_linear_x_mps=0.08,
            nav_age_s=0.1,
            safety_blocked=True,
            recovery_started_s=0.0,
            recovery_active_until_s=0.0,
            last_recovery_end_s=1.0,
            now_s=1.2,
            turn_direction=1,
            config=cfg,
        )

        self.assertFalse(decision.active)
        self.assertEqual(decision.reason, "cooldown")

    def test_active_recovery_backs_up_then_turns(self) -> None:
        cfg = BlockedForwardRecoveryConfig(backup_distance_m=0.05, backup_speed_mps=0.05, angular_speed_radps=0.2)

        backing = recovery_decision(
            nav_linear_x_mps=0.08,
            nav_age_s=0.1,
            safety_blocked=True,
            recovery_started_s=10.0,
            recovery_active_until_s=12.0,
            last_recovery_end_s=-10.0,
            now_s=10.5,
            turn_direction=-1,
            config=cfg,
            blocked_duration_s=5.0,
        )
        turning = recovery_decision(
            nav_linear_x_mps=0.08,
            nav_age_s=0.1,
            safety_blocked=True,
            recovery_started_s=10.0,
            recovery_active_until_s=12.0,
            last_recovery_end_s=-10.0,
            now_s=11.2,
            turn_direction=-1,
            config=cfg,
            blocked_duration_s=5.0,
        )

        self.assertEqual(backing.reason, "active_backup")
        self.assertEqual(backing.linear_x_mps, -0.05)
        self.assertEqual(backing.angular_z_radps, 0.0)
        self.assertEqual(turning.reason, "active_turn")
        self.assertEqual(turning.linear_x_mps, 0.0)
        self.assertEqual(turning.angular_z_radps, -0.2)

    def test_turns_toward_more_open_sector(self) -> None:
        cfg = BlockedForwardRecoveryConfig()
        ranges = (0.7, 1.8, 2.2, 0.8)

        direction = choose_turn_direction(
            ranges,
            angle_min=-0.6,
            angle_increment=0.4,
            range_min=0.12,
            range_max=2.5,
            config=cfg,
        )

        self.assertEqual(direction, 1)
