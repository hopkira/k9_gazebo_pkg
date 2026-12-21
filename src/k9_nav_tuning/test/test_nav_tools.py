"""Static tests for k9_nav_tuning tooling (no ROS, Gazebo or Docker needed)."""
import math
import sys
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parent / 'tools'
if not TOOLS.is_dir():
    # Installed layout: share/k9_nav_tuning/test -> lib/k9_nav_tuning.
    TOOLS = HERE.parent.parent.parent / 'lib' / 'k9_nav_tuning'
sys.path.insert(0, str(TOOLS))

from doorway_world import (  # noqa: E402
    Scenario,
    build_sdf,
    scenario_metadata,
    write_world,
)
from nav_geometry import (  # noqa: E402
    footprint_circle_clearance,
    footprint_polygon,
    min_box_clearance,
    path_min_clearance,
)
from nav_overlay import (  # noqa: E402
    build_overlay,
    build_overlay_from_mapping,
    deep_merge,
    load_yaml,
)
from nav_sweep import build_runs  # noqa: E402


class DoorwayWorldTest(unittest.TestCase):
    def test_never_contains_absolute_home_or_workspace_paths(self):
        meta = scenario_metadata(Scenario())
        text = build_sdf(meta)
        ET.fromstring(text)
        self.assertNotIn('/home/', text)
        self.assertNotIn('/Users/', text)
        self.assertIn('k9_doorway', text)
        for name in ('door_wall_left', 'door_wall_right',
                     'corridor_left', 'corridor_right'):
            self.assertIn(f'link name="{name}"', text)

    def test_door_opening_matches_requested_width(self):
        for width in (0.55, 0.70, 0.80, 1.00):
            meta = scenario_metadata(Scenario(door_width=width))
            door_boxes = [b for b in meta['boxes'] if b['kind'] == 'door']
            self.assertEqual(len(door_boxes), 2)
            # Mirror across the door centre; inner edges are width/2 away.
            centers = sorted(b['center'][1] for b in door_boxes)
            inner_gap = (
                centers[0] + door_boxes[0]['size'][1] / 2
            ) * -1 + (centers[1] - door_boxes[1]['size'][1] / 2)
            self.assertAlmostEqual(inner_gap, width, places=6)

    def test_offset_and_angle_move_opening_and_goal(self):
        sc = Scenario(door_width=0.8, door_offset=0.3,
                      approach_angle_deg=15.0, goal_depth=1.2)
        meta = scenario_metadata(sc)
        self.assertAlmostEqual(meta['door_center'][0], sc.door_x)
        self.assertAlmostEqual(meta['door_center'][1], 0.3)
        theta = math.radians(15.0)
        gx = sc.door_x + math.cos(theta) * 1.2
        gy = 0.3 + math.sin(theta) * 1.2
        self.assertAlmostEqual(meta['goal']['x'], gx, places=6)
        self.assertAlmostEqual(meta['goal']['y'], gy, places=6)
        # Default goal yaw follows the doorway approach angle.
        self.assertAlmostEqual(meta['goal']['yaw_deg'], 15.0)

    def test_invalid_scenarios_rejected(self):
        with self.assertRaises(ValueError):
            Scenario(door_width=0.20)
        with self.assertRaises(ValueError):
            Scenario(door_offset=10.0)
        with self.assertRaises(ValueError):
            Scenario(door_x=-1.0, corridor_start_x=-0.6)

    def test_follow_person_model_only_when_requested(self):
        plain = build_sdf(scenario_metadata(Scenario()))
        self.assertNotIn('follow_target_person', plain)
        with_person = build_sdf(
            scenario_metadata(Scenario(follow_person=True))
        )
        self.assertIn('name="follow_target_person"', with_person)
        self.assertIn('<cylinder><radius>0.25</radius>'
                      '<length>1.45</length></cylinder>', with_person)
        self.assertIn('<sphere><radius>0.18</radius></sphere>', with_person)

    def test_write_world_creates_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'nested' / 'world.sdf'
            meta = write_world(path, Scenario(door_width=0.75))
            self.assertTrue(path.is_file())
            ET.parse(path)
            self.assertEqual(meta['goal']['yaw_deg'], 0.0)


class GeometryTest(unittest.TestCase):
    def setUp(self):
        self.meta = scenario_metadata(Scenario(
            door_x=2.0, door_width=0.80, door_offset=0.0,
        ))

    def test_centered_footprint_has_positive_clearance_in_corridor(self):
        poly = footprint_polygon(0.0, 0.0, 0.0)
        clearance, box = min_box_clearance(poly, self.meta['boxes'])
        self.assertGreater(clearance, 0.5)
        self.assertIn(box, ('corridor_left', 'corridor_right'))

    def test_footprint_overlapping_wall_has_negative_clearance(self):
        poly = footprint_polygon(2.0, 0.5, 0.0)
        clearance, box = min_box_clearance(poly, self.meta['boxes'])
        self.assertLess(clearance, 0.0)
        self.assertEqual(box, 'door_wall_left')

    def test_goal_along_centerline_clears_doorway_wall(self):
        goal = self.meta['goal']
        poly = footprint_polygon(goal['x'], goal['y'], goal['yaw'])
        clearance, _ = min_box_clearance(poly, self.meta['boxes'])
        self.assertGreater(clearance, 0.4)

    def test_follow_person_sized_circle_clearance(self):
        # Nominal heel geometry: person centre 0.55 m left of K9 and 0.056 m
        # behind; 0.25 m person radius vs 0.245 m footprint half-width.
        clearance = footprint_circle_clearance(
            0.0, 0.0, 0.0, -0.056, 0.55, 0.25
        )
        self.assertAlmostEqual(clearance, 0.55 - 0.245 - 0.25, places=6)
        ahead = footprint_circle_clearance(
            0.0, 0.0, 0.0, 0.8, 0.0, 0.25
        )
        self.assertAlmostEqual(ahead, 0.8 - 0.525 - 0.25, places=6)
        overlap = footprint_circle_clearance(
            0.0, 0.0, 0.0, 0.2, 0.0, 0.25
        )
        self.assertLess(overlap, 0.0)
        rotated = footprint_circle_clearance(
            0.0, 0.0, math.pi / 2.0, -0.55, 0.0, 0.25
        )
        self.assertAlmostEqual(rotated, 0.55 - 0.245 - 0.25, places=6)

    def test_path_through_offset_door_can_collide(self):
        points = [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
        meta = scenario_metadata(Scenario(door_offset=0.5, door_width=0.6))
        clearance, box = path_min_clearance(points, meta['boxes'])
        self.assertLessEqual(clearance, 0.0)
        self.assertIn('door_wall', box)


class OverlayTest(unittest.TestCase):
    def test_build_overlay_from_dotted_overrides(self):
        overlay = build_overlay([
            'controller_server.ros__parameters.FollowPath.desired_linear_vel='
            '0.07',
            'velocity_smoother.ros__parameters.max_velocity=[0.08, 0.0, 0.20]',
        ])
        self.assertEqual(
            overlay['controller_server']['ros__parameters']['FollowPath']
            ['desired_linear_vel'],
            0.07,
        )
        self.assertEqual(
            overlay['velocity_smoother']['ros__parameters']['max_velocity'],
            [0.08, 0.0, 0.20],
        )

    def test_deep_merge_preserves_siblings(self):
        base = {'a': {'b': {'keep': 1, 'change': 2}}}
        merged = deep_merge(base, {'a': {'b': {'change': 3}}})
        self.assertEqual(merged, {'a': {'b': {'keep': 1, 'change': 3}}})
        self.assertIs(merged, base)

    def test_build_overlay_from_mapping_merges_base(self):
        base = {'a': {'b': {'keep': 1}}}
        overlay = build_overlay_from_mapping({'a.b.new': 2}, base=base)
        self.assertEqual(overlay['a']['b'], {'keep': 1, 'new': 2})
        self.assertNotIn('new', base['a']['b'])


class SweepTest(unittest.TestCase):
    def test_grid_expands_scenarios_and_tunings(self):
        spec = {
            'scenario': {
                'door_width': [0.7, 0.8],
                'door_offset': [0.0, 0.1],
                'approach_angle_deg': [0.0],
            },
            'tuning': [
                {'name': 'baseline', 'overrides': {}},
                {'name': 'slow', 'overrides': {
                    'controller_server.ros__parameters.'
                    'FollowPath.desired_linear_vel': 0.07,
                }},
            ],
        }
        runs = build_runs(spec, Path('.'))
        self.assertEqual(len(runs), 8)
        names = [run['name'] for run in runs]
        self.assertEqual(len(names), len(set(names)))
        self.assertTrue(names[0].startswith('baseline__w0.7_off0_ang0'))
        slow = [run for run in runs if run['tuning'] == 'slow'][0]
        self.assertEqual(
            slow['overlay']['controller_server']['ros__parameters']
            ['FollowPath']['desired_linear_vel'],
            0.07,
        )

    def test_scalar_only_spec_runs_once(self):
        runs = build_runs({'scenario': {'door_width': 0.8}}, Path('.'))
        self.assertEqual(len(runs), 1)
        self.assertEqual(runs[0]['axes']['door_width'], 0.8)

    def test_default_sweep_ignores_ld06_self_returns_and_keeps_safe_inflation(self):
        config_dir = HERE.parent / 'config'
        spec = load_yaml(config_dir / 'sweep_doorway.yaml')
        self.assertEqual(spec['base_overlay'], 'sim_scan_overlay.yaml')
        runs = build_runs(spec, config_dir)
        self.assertEqual(len(runs), 12)
        for run in runs:
            overlay = run['overlay']
            for costmap in ('global_costmap', 'local_costmap'):
                params = overlay[costmap][costmap]['ros__parameters']
                self.assertEqual(
                    params['obstacle_layer']['scan']['obstacle_min_range'],
                    0.35,
                )
                padding = params['footprint_padding']
                inflation = params['inflation_layer']['inflation_radius']
                inscribed = 0.245 + padding
                self.assertGreaterEqual(
                    inflation, inscribed,
                    f'{run["name"]} {costmap} inflation below inscribed radius',
                )


if __name__ == '__main__':
    unittest.main()
