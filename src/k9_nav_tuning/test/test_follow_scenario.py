"""Offline tests for the simulated follow target route and UWB ranges."""
import math
import random
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parent / 'tools'
if not TOOLS.is_dir():
    TOOLS = HERE.parent.parent.parent / 'lib' / 'k9_nav_tuning'
sys.path.insert(0, str(TOOLS))

from follow_scenario import (  # noqa: E402
    DEFAULT_ROUTE,
    FollowRoute,
    Keyframe,
    heel_pose,
    synthetic_ranges,
    world_to_base,
)


class FollowScenarioTest(unittest.TestCase):
    def test_default_route_waits_walks_stops_and_turns(self):
        route = FollowRoute()
        start = route.sample(0.5)
        self.assertAlmostEqual(start.x_m, 0.70)
        self.assertAlmostEqual(start.y_m, 0.0)
        self.assertAlmostEqual(start.speed_mps, 0.0)

        walking = route.sample(5.0)
        self.assertAlmostEqual(walking.x_m, 1.30)
        self.assertAlmostEqual(walking.y_m, 0.0)
        self.assertAlmostEqual(walking.speed_mps, 0.15)

        paused = route.sample(9.5)
        self.assertAlmostEqual(paused.x_m, 1.90)
        self.assertAlmostEqual(paused.speed_mps, 0.0)

        turning = route.sample(11.5)
        self.assertAlmostEqual(turning.x_m, 1.90)
        self.assertAlmostEqual(turning.y_m, 0.0)
        self.assertAlmostEqual(turning.yaw_rad, -math.pi / 4.0)
        self.assertAlmostEqual(turning.speed_mps, 0.0)

        after_turn = route.sample(14.0)
        self.assertAlmostEqual(after_turn.yaw_rad, -math.pi / 2.0)
        self.assertAlmostEqual(after_turn.y_m, -0.225)
        self.assertAlmostEqual(after_turn.speed_mps, 0.15)

        end = route.sample(17.0)
        self.assertAlmostEqual(end.y_m, -0.50)
        self.assertAlmostEqual(end.speed_mps, 0.0)

    def test_invalid_route_rejected(self):
        with self.assertRaises(ValueError):
            FollowRoute([Keyframe(0.0, 0.0, 0.0, 0.0)])
        with self.assertRaises(ValueError):
            FollowRoute([
                Keyframe(0.0, 0.0, 0.0, 0.0),
                Keyframe(0.0, 1.0, 0.0, 0.0),
            ])
        with self.assertRaises(ValueError):
            FollowRoute([
                Keyframe(0.0, 0.0, 0.0, 0.0),
                Keyframe(1.0, math.nan, 0.0, 0.0),
            ])
        with self.assertRaises(ValueError):
            FollowRoute().sample(math.inf)

    def test_default_route_is_available_for_inspection(self):
        self.assertGreaterEqual(len(DEFAULT_ROUTE), 2)

    def test_heel_pose_matches_expected_right_side(self):
        x, y, yaw = heel_pose(1.0, 0.0, 0.0)
        self.assertAlmostEqual(x, 0.85)
        self.assertAlmostEqual(y, -0.55)
        self.assertAlmostEqual(yaw, 0.0)
        x, y, yaw = heel_pose(1.0, 0.0, -math.pi / 2.0)
        self.assertAlmostEqual(x, 0.45)
        self.assertAlmostEqual(y, 0.15)
        self.assertAlmostEqual(yaw, -math.pi / 2.0)

    def test_world_to_base_rotates_into_robot_frame(self):
        bx, by = world_to_base(1.0, 1.0, 1.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(bx, 1.0)
        self.assertAlmostEqual(by, 0.0)
        bx, by = world_to_base(0.0, 0.0, 1.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(bx, 0.0)
        self.assertAlmostEqual(by, 1.0)

    def test_synthetic_ranges_match_fixed_height_geometry(self):
        anchors = [(0.5, 0.0, 0.65), (1.0, 0.0, 0.65)]
        ranges = synthetic_ranges(0.0, 0.0, anchors, tag_height_m=0.65)
        self.assertAlmostEqual(ranges[0], 0.5)
        self.assertAlmostEqual(ranges[1], 1.0)

        ranges = synthetic_ranges(0.0, 0.0, [(0.0, 0.0, 1.0)],
                                  tag_height_m=0.65)
        self.assertAlmostEqual(ranges[0], 0.35)

    def test_range_noise_is_seeded_and_range_limited(self):
        anchors = [(0.0, 0.0, 0.5), (0.5, 0.0, 0.5)]
        a = synthetic_ranges(0.2, 0.1, anchors, sigma_m=0.03,
                             rng=random.Random(4))
        b = synthetic_ranges(0.2, 0.1, anchors, sigma_m=0.03,
                             rng=random.Random(4))
        self.assertEqual(a, b)
        self.assertTrue(all(math.isfinite(v) for v in a))
        limited = synthetic_ranges(
            10.0, 0.0, anchors, max_range_m=2.0
        )
        self.assertTrue(all(math.isnan(v) for v in limited))
        bad = synthetic_ranges(0.0, 0.0, [(0.0, math.nan, 0.5)])
        self.assertTrue(math.isnan(bad[0]))


if __name__ == '__main__':
    unittest.main()
