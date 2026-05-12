from math import pi
from unittest import TestCase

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
