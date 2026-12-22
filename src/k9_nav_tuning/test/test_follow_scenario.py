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
    route_for_name,
    synthetic_ranges,
    world_to_base,
)
from uwb_sim_model import (  # noqa: E402
    RESPONDER_IDS,
    SurveyUwbSimulator,
    right_pocket_tag,
    survey_bias_for_person,
)


class FollowScenarioTest(unittest.TestCase):
    def test_default_route_waits_walks_curves_and_stops(self):
        route = FollowRoute()
        start = route.sample(0.5)
        self.assertAlmostEqual(start.x_m, 0.60)
        self.assertAlmostEqual(start.y_m, 0.55)
        self.assertAlmostEqual(start.yaw_rad, 0.0)
        self.assertAlmostEqual(start.speed_mps, 0.0)

        # The target waits steadily while K9 reaches right-hand heel.
        held = route.sample(3.95)
        self.assertAlmostEqual(held.x_m, 0.60)
        self.assertAlmostEqual(held.y_m, 0.55)
        self.assertAlmostEqual(held.yaw_rad, 0.0)
        self.assertAlmostEqual(held.speed_mps, 0.0)
        self.assertGreater(route.sample(4.05).x_m, 0.60)

        # Check key geometric waypoints and their curve speed limits.
        expected = [
            # t, x, y, yaw, max speed
            (10.0, 4.197, 0.550, 0.000, 1.20),   # straight at walking speed
            (13.0, 6.876, 0.353, -0.525, 0.85),  # right 90 deg, R 1.4 m
            (15.0, 7.583, -0.994, -1.558, 0.85), # right 90 deg end
            (18.0, 7.658, -3.255, -1.216, 0.70), # left 90 deg, R 1.0 m
            (20.0, 8.679, -3.918, -0.033, 0.70), # left 90 deg end
            (22.0, 10.124, -3.992, -0.321, 0.80),# right 90 deg, R 1.2 m
            (24.0, 10.950, -5.131, -1.514, 0.80),# right 90 deg end
            (26.0, 10.956, -6.729, -1.571, 0.75),# south straight
            (28.0, 11.347, -7.912, -0.620, 0.70),# left 90 deg, R 0.9 m
            (30.0, 12.662, -8.094, 0.000, 0.80), # final east straight
        ]
        for t_s, x, y, yaw, max_speed in expected:
            sample = route.sample(t_s)
            self.assertAlmostEqual(sample.x_m, x, delta=0.08)
            self.assertAlmostEqual(sample.y_m, y, delta=0.08)
            self.assertAlmostEqual(
                math.atan2(math.sin(sample.yaw_rad - yaw),
                           math.cos(sample.yaw_rad - yaw)),
                0.0, delta=0.05,
            )
            self.assertGreater(sample.speed_mps, 0.05)
            self.assertLessEqual(sample.speed_mps, max_speed)

        # Straight-section speed should reach the 1.20 m/s walking speed;
        # the right-hand heel must stay within K9's 1.3 m/s envelope.
        max_target = 0.0
        max_heel = 0.0
        end_t = route.keyframes[-1].t_s
        steps = int(round(end_t / 0.01))
        for i in range(steps + 1):
            t = end_t * i / steps
            sample = route.sample(t)
            max_target = max(max_target, sample.speed_mps)
            nxt = route.sample(min(end_t, t + 0.01))
            heel_a = heel_pose(sample.x_m, sample.y_m, sample.yaw_rad)
            heel_b = heel_pose(nxt.x_m, nxt.y_m, nxt.yaw_rad)
            heel_speed = math.hypot(
                heel_b[0] - heel_a[0], heel_b[1] - heel_a[1]
            ) / 0.01
            max_heel = max(max_heel, heel_speed)
        self.assertGreater(max_target, 1.15)
        self.assertLessEqual(max_target, 1.21)
        self.assertGreater(max_heel, 0.9)
        self.assertLessEqual(max_heel, 1.25)

        end = route.sample(end_t)
        self.assertAlmostEqual(end.x_m, 14.144, delta=0.04)
        self.assertAlmostEqual(end.y_m, -8.094, delta=0.04)
        self.assertAlmostEqual(
            abs(math.atan2(math.sin(end.yaw_rad), math.cos(end.yaw_rad))),
            0.0, delta=0.03,
        )
        self.assertAlmostEqual(end.speed_mps, 0.0)
        self.assertAlmostEqual(end_t, 35.35, delta=0.1)

    def test_emergency_stop_routes_start_at_side_heel_and_stop_abruptly(self):
        stop_route = route_for_name('person_stop')
        start = stop_route.sample(0.0)
        self.assertAlmostEqual(start.x_m, 0.0)
        self.assertAlmostEqual(start.y_m, 0.75)
        self.assertAlmostEqual(start.yaw_rad, 0.0)
        moving = stop_route.sample(10.99)
        self.assertGreater(moving.speed_mps, 1.0)
        stopped = stop_route.sample(11.01)
        self.assertAlmostEqual(stopped.x_m, moving.x_m, delta=0.05)
        self.assertGreater(stopped.x_m, 4.0)
        straight = route_for_name('straight_walk')
        self.assertAlmostEqual(straight.sample(0.0).x_m, 0.0)
        self.assertAlmostEqual(straight.sample(0.0).y_m, 0.75)
        self.assertGreater(straight.sample(12.0).x_m, 5.0)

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

    def test_in_place_turn_routes_rotate_without_translating(self):
        for name, expected in (
            ('turn_left_standing', math.pi / 2.0),
            ('turn_right_standing', -math.pi / 2.0),
        ):
            route = route_for_name(name)
            before = route.sample(5.0)
            during = route.sample(6.2)
            after = route.sample(7.0)
            self.assertAlmostEqual(before.x_m, after.x_m, places=6)
            self.assertAlmostEqual(before.y_m, after.y_m, places=6)
            self.assertAlmostEqual(before.speed_mps, 0.0, places=6)
            self.assertAlmostEqual(during.speed_mps, 0.0, places=6)
            self.assertAlmostEqual(after.yaw_rad, expected, places=6)
            self.assertNotAlmostEqual(
                before.yaw_rad, after.yaw_rad, places=3
            )

    def test_heel_pose_matches_expected_right_side(self):
        x, y, yaw = heel_pose(1.0, 0.0, 0.0)
        self.assertAlmostEqual(x, 1.056)
        self.assertAlmostEqual(y, -0.55)
        self.assertAlmostEqual(yaw, 0.0)
        x, y, yaw = heel_pose(1.0, 0.0, -math.pi / 2.0)
        self.assertAlmostEqual(x, 0.45)
        self.assertAlmostEqual(y, -0.056)
        self.assertAlmostEqual(yaw, -math.pi / 2.0)

        # When K9 is at the heel goal, the person sits at x=-0.056 m,
        # between base_link (0) and the LD06 (-0.112 m), and +0.55 m left.
        hx, hy, hyaw = heel_pose(0.0, 0.0, 0.0)
        tx_in_k9, ty_in_k9 = world_to_base(0.0, 0.0, hx, hy, hyaw)
        self.assertAlmostEqual(tx_in_k9, -0.056)
        self.assertAlmostEqual(ty_in_k9, 0.55)
        self.assertGreater(tx_in_k9, -0.112)
        self.assertLess(tx_in_k9, 0.0)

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

    def test_survey_uwb_model_tag_offset_and_bias_field(self):
        self.assertEqual(RESPONDER_IDS[0], "uwb_head")
        self.assertAlmostEqual(right_pocket_tag(0.0, 0.0, 0.0)[0], 0.0)
        self.assertAlmostEqual(right_pocket_tag(0.0, 0.0, 0.0)[1], -0.20)
        # Person facing 90 deg left: their right side is +x in K9 frame.
        tx, ty = right_pocket_tag(0.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(tx, 0.20)
        self.assertAlmostEqual(ty, 0.0)
        self.assertEqual(len(survey_bias_for_person(1.0, 0.0)), 5)
        bias = survey_bias_for_person(1.0, 0.0)
        self.assertAlmostEqual(bias[0], -0.088, places=6)
        self.assertAlmostEqual(bias[4], 0.516, places=6)
        # Clamped radius fields and bearing interpolation are deterministic.
        self.assertEqual(
            survey_bias_for_person(0.2, 0.0),
            survey_bias_for_person(1.0, 0.0),
        )
        self.assertEqual(
            survey_bias_for_person(3.0, 0.0),
            survey_bias_for_person(2.0, 0.0),
        )
        mid = survey_bias_for_person(
            math.cos(math.radians(22.5)), math.sin(math.radians(22.5))
        )
        self.assertAlmostEqual(mid[0], (-0.088 + 0.031) / 2.0, places=3)

    def test_survey_uwb_model_is_seeded_quantized_and_has_missing(self):
        anchors = [
            (0.39, -0.05, 0.59),
            (0.18, -0.12, 0.36),
            (0.13, 0.115, 0.44),
            (-0.455, -0.15, 0.065),
            (-0.29, 0.085, 0.40),
        ]
        a = SurveyUwbSimulator(seed=11)
        b = SurveyUwbSimulator(seed=11)
        series_a = []
        series_b = []
        for i in range(120):
            t = 1.0 + i * 0.2
            ra = a.sample(t, -0.056, 0.55, 0.0, anchors)
            rb = b.sample(t, -0.056, 0.55, 0.0, anchors)
            self.assertEqual(ra, rb)
            series_a.append(ra)
            series_b.append(rb)
        finite = [r for row in series_a for r in row if math.isfinite(r)]
        self.assertGreater(len(finite), 400)
        self.assertTrue(all(abs(r * 100.0 - round(r * 100.0)) < 1e-6
                            for r in finite))
        # RL had ~1% missing in survey_006; with fixed seed some NaNs occur.
        self.assertTrue(any(not math.isfinite(r)
                            for row in series_a for r in row))

    def test_survey_uwb_model_reproduces_bias_and_error_scale(self):
        anchors = [
            (0.39, -0.05, 0.59),
            (0.18, -0.12, 0.36),
            (0.13, 0.115, 0.44),
            (-0.455, -0.15, 0.065),
            (-0.29, 0.085, 0.40),
        ]
        sim = SurveyUwbSimulator(seed=5, outlier_scale=0.0)
        person_x, person_y = 0.0, 1.0
        tag_x, tag_y = right_pocket_tag(person_x, person_y, 0.0)
        residuals = [[] for _ in range(5)]
        for i in range(1000):
            row = sim.sample(
                1.0 + i * 0.2, person_x, person_y, 0.0, anchors
            )
            for k, raw in enumerate(row):
                if not math.isfinite(raw):
                    continue
                ax, ay, az = anchors[k]
                true_r = math.sqrt(
                    (ax - tag_x) ** 2 + (ay - tag_y) ** 2
                    + (az - 0.65) ** 2
                )
                residuals[k].append(raw - true_r)
        biases = survey_bias_for_person(person_x, person_y)
        for k in range(5):
            self.assertAlmostEqual(
                sum(residuals[k]) / len(residuals[k]),
                biases[k], delta=0.035,
            )
            self.assertGreater(len(residuals[k]), 960)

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
