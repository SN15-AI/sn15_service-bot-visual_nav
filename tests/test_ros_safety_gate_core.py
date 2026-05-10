from pathlib import Path
import sys
from unittest import TestCase
import xml.etree.ElementTree as ET

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup"))

from sn15_bringup.safety_gate_core import SafetyGateConfig, clamp_velocity


class SafetyGateCoreTests(TestCase):
    def test_rejects_invalid_watchdog_timeout(self) -> None:
        with self.assertRaisesRegex(ValueError, "watchdog_timeout_s"):
            SafetyGateConfig(watchdog_timeout_s=0.0).validate()

    def test_rejects_invalid_zero_publish_period(self) -> None:
        with self.assertRaisesRegex(ValueError, "zero_publish_period_s"):
            SafetyGateConfig(zero_publish_period_s=-0.1).validate()

    def test_rejects_invalid_state_publish_period(self) -> None:
        with self.assertRaisesRegex(ValueError, "state_publish_period_s"):
            SafetyGateConfig(state_publish_period_s=0.0).validate()

    def test_accepts_positive_periods(self) -> None:
        SafetyGateConfig(watchdog_timeout_s=0.35, zero_publish_period_s=0.05, state_publish_period_s=1.0).validate()

    def test_rejects_invalid_velocity_limits(self) -> None:
        with self.assertRaisesRegex(ValueError, "max_linear_mps"):
            SafetyGateConfig(max_linear_mps=0.0).validate()
        with self.assertRaisesRegex(ValueError, "max_angular_radps"):
            SafetyGateConfig(max_angular_radps=0.0).validate()

    def test_clamps_velocity_symmetrically(self) -> None:
        self.assertEqual(clamp_velocity(1.0, 0.25), 0.25)
        self.assertEqual(clamp_velocity(-1.0, 0.25), -0.25)
        self.assertEqual(clamp_velocity(0.1, 0.25), 0.1)

    def test_abort_on_stuck_behavior_tree_has_no_motion_recovery_actions(self) -> None:
        tree_dir = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "behavior_trees"
        for tree_name in ("sn15_abort_on_stuck.xml", "sn15_through_poses_abort_on_stuck.xml"):
            root = ET.parse(tree_dir / tree_name).getroot()
            tags = {element.tag for element in root.iter()}

            self.assertNotIn("Spin", tags)
            self.assertNotIn("BackUp", tags)
            self.assertNotIn("Wait", tags)

    def test_nav2_params_do_not_load_motion_recovery_plugins(self) -> None:
        params_path = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "config" / "nav2_params.yaml"
        params = yaml.safe_load(params_path.read_text())
        bt_plugins = params["bt_navigator"]["ros__parameters"]["plugin_lib_names"]
        behavior_plugins = params["behavior_server"]["ros__parameters"]["behavior_plugins"]

        self.assertIn("nav2_back_up_action_bt_node", bt_plugins)
        self.assertIn("nav2_spin_action_bt_node", bt_plugins)
        self.assertIn("nav2_wait_action_bt_node", bt_plugins)
        self.assertNotIn("spin", behavior_plugins)
        self.assertNotIn("backup", behavior_plugins)
        self.assertEqual(behavior_plugins, ["wait"])

    def test_fastdds_profile_disables_builtin_shm_transport(self) -> None:
        profile_path = Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "sn15_bringup" / "config" / "fastdds_no_shm.xml"
        root = ET.parse(profile_path).getroot()
        text_by_tag = {element.tag.split("}")[-1]: (element.text or "").strip() for element in root.iter()}

        self.assertEqual(text_by_tag["type"], "UDPv4")
        self.assertEqual(text_by_tag["useBuiltinTransports"], "false")
