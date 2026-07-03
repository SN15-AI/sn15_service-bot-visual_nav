from math import pi
from pathlib import Path
from unittest import TestCase

from sn15_bringup.map_odom_anchor import persisted_pose_defines_odom_origin, startup_pose_source_order
from sn15_bringup.map_odom_anchor_core import (
    Pose2D,
    Transform2D,
    compose,
    inverse,
    map_to_odom_from_pose_estimate,
)


class MapOdomAnchorCoreTests(TestCase):
    def test_composes_map_to_odom_from_clicked_map_pose_and_current_odom_pose(self) -> None:
        odom_base = Pose2D(x=1.0, y=0.0, yaw=0.0)
        map_base = Pose2D(x=3.0, y=4.0, yaw=0.0)

        map_odom = map_to_odom_from_pose_estimate(map_base, odom_base)

        self.assertAlmostEqual(map_odom.x, 2.0)
        self.assertAlmostEqual(map_odom.y, 4.0)
        self.assertAlmostEqual(map_odom.yaw, 0.0)
        base_in_map = compose(map_odom, Transform2D(odom_base.x, odom_base.y, odom_base.yaw))
        self.assertAlmostEqual(base_in_map.x, map_base.x)
        self.assertAlmostEqual(base_in_map.y, map_base.y)

    def test_inverse_round_trips_transform(self) -> None:
        transform = Transform2D(1.2, -0.4, pi / 3)

        identity = compose(transform, inverse(transform))

        self.assertAlmostEqual(identity.x, 0.0)
        self.assertAlmostEqual(identity.y, 0.0)
        self.assertAlmostEqual(identity.yaw, 0.0)

    def test_startup_pose_source_prefers_saved_home_when_configured(self) -> None:
        self.assertEqual(
            startup_pose_source_order("saved_home", saved_home_defines_odom_origin=True),
            ["saved_home", "current_pose", "map_odom_anchor"],
        )
        self.assertEqual(
            startup_pose_source_order("last_known", saved_home_defines_odom_origin=True),
            ["current_pose", "saved_home", "map_odom_anchor"],
        )
        self.assertEqual(
            startup_pose_source_order("auto", saved_home_defines_odom_origin=True),
            ["saved_home", "current_pose", "map_odom_anchor"],
        )

    def test_only_saved_home_can_define_odom_origin_on_startup(self) -> None:
        self.assertTrue(
            persisted_pose_defines_odom_origin("saved_home", saved_home_defines_odom_origin=True)
        )
        self.assertFalse(
            persisted_pose_defines_odom_origin("current_pose", saved_home_defines_odom_origin=True)
        )
        self.assertFalse(
            persisted_pose_defines_odom_origin("map_odom_anchor", saved_home_defines_odom_origin=True)
        )
        self.assertFalse(
            persisted_pose_defines_odom_origin("saved_home", saved_home_defines_odom_origin=False)
        )

    def test_map_anchor_exposes_safe_reset_to_saved_home_service(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "ros2_ws/src/sn15_bringup/sn15_bringup/map_odom_anchor.py"
        ).read_text(encoding="utf-8")

        self.assertIn('self.create_service(Trigger, "~/reset_to_saved_home"', source)
        self.assertIn("def _on_reset_to_saved_home", source)
        self.assertIn("map_to_odom_from_pose_estimate(home_map_base, self._latest_odom_base)", source)
        self.assertIn('_reset_traversed_path_segment("reset_to_saved_home"', source)

    def test_map_anchor_can_run_without_vslam_health_for_wheel_odom(self) -> None:
        source = (
            Path(__file__).resolve().parents[1]
            / "ros2_ws/src/sn15_bringup/sn15_bringup/map_odom_anchor.py"
        ).read_text(encoding="utf-8")

        self.assertIn('self.declare_parameter("require_vslam_health", True)', source)
        self.assertIn("self._require_vslam_health", source)
        self.assertIn("if self._require_vslam_health and not self._vslam_ready", source)
