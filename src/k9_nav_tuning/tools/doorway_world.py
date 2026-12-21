#!/usr/bin/env python3
"""Generate a simple, deterministic doorway world for K9 Nav2 tuning.

The robot always spawns at the origin facing +X (the simulation launch fixes
that pose). Geometry is expressed in world coordinates:

* a corridor from ``corridor_start_x`` to just before the doorway wall,
* a doorway wall at ``door_x`` rotated by ``approach_angle_deg`` about its
  opening centre, with an opening of ``door_width`` at ``door_offset``,
* a goal beyond the opening along the doorway normal.

Only stdlib is required so the generator can also be used outside ROS.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional
import xml.etree.ElementTree as ET


@dataclass
class Scenario:
    door_x: float = 2.0
    door_width: float = 0.80
    door_offset: float = 0.0
    approach_angle_deg: float = 0.0
    corridor_width: float = 1.8
    corridor_start_x: float = -0.60
    corridor_end_margin: float = 0.20
    door_thickness: float = 0.12
    corridor_thickness: float = 0.10
    wall_height: float = 1.50
    wall_half_span: float = 3.0
    goal_depth: float = 1.40
    goal_x: Optional[float] = None
    goal_y: Optional[float] = None
    goal_yaw_deg: Optional[float] = None
    follow_person: bool = False
    follow_person_x: float = 0.60
    follow_person_y: float = 0.55

    def __post_init__(self):
        if self.door_width <= 0.30:
            raise ValueError('door_width must exceed 0.30 m')
        if abs(self.door_offset) + self.door_width / 2 >= self.wall_half_span:
            raise ValueError('door opening does not fit within the doorway wall')
        if self.corridor_width <= 0.0:
            raise ValueError('corridor_width must be positive')
        if self.door_thickness <= 0.0 or self.corridor_thickness <= 0.0:
            raise ValueError('wall thickness must be positive')
        if self.wall_height <= 0.5:
            raise ValueError('wall_height must exceed 0.5 m')
        if self.goal_depth <= 0.0:
            raise ValueError('goal_depth must be positive')
        if self.corridor_start_x >= self.door_x - self.corridor_end_margin:
            raise ValueError('corridor ends beyond the doorway wall')


def _rotate(x: float, y: float, yaw: float):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * x - s * y, s * x + c * y)


def scenario_metadata(sc: Scenario) -> dict:
    theta = math.radians(sc.approach_angle_deg)
    center = (sc.door_x, sc.door_offset)
    normal = (math.cos(theta), math.sin(theta))
    tangent = (-math.sin(theta), math.cos(theta))

    boxes = []
    # Doorway wall: two segments either side of the opening.
    segment_length = sc.wall_half_span - sc.door_width / 2
    for side, name in ((1.0, 'door_wall_left'), (-1.0, 'door_wall_right')):
        local_y = side * (sc.door_width / 2 + segment_length / 2)
        dx, dy = _rotate(0.0, local_y, theta)
        boxes.append({
            'name': name,
            'kind': 'door',
            'center': [center[0] + dx, center[1] + dy],
            'size': [sc.door_thickness, segment_length],
            'yaw': theta,
        })

    # Corridor side walls run along +X on each side of the approach.
    corridor_end = sc.door_x - sc.corridor_end_margin
    corridor_length = corridor_end - sc.corridor_start_x
    if corridor_length > 0.0:
        corridor_center_x = (sc.corridor_start_x + corridor_end) / 2
        for side, name in ((1.0, 'corridor_left'), (-1.0, 'corridor_right')):
            boxes.append({
                'name': name,
                'kind': 'corridor',
                'center': [corridor_center_x, side * sc.corridor_width / 2],
                'size': [corridor_length, sc.corridor_thickness],
                'yaw': 0.0,
            })

    edge_a = [center[0] + tangent[0] * sc.door_width / 2,
              center[1] + tangent[1] * sc.door_width / 2]
    edge_b = [center[0] - tangent[0] * sc.door_width / 2,
              center[1] - tangent[1] * sc.door_width / 2]

    default_goal_x = center[0] + normal[0] * sc.goal_depth
    default_goal_y = center[1] + normal[1] * sc.goal_depth
    goal_x = default_goal_x if sc.goal_x is None else sc.goal_x
    goal_y = default_goal_y if sc.goal_y is None else sc.goal_y
    goal_yaw_deg = (sc.approach_angle_deg
                    if sc.goal_yaw_deg is None else sc.goal_yaw_deg)
    goal_yaw = math.radians(goal_yaw_deg)

    return {
        'scenario': asdict(sc),
        'boxes': boxes,
        'door_center': list(center),
        'door_normal': list(normal),
        'door_edges': [edge_a, edge_b],
        'goal': {'x': goal_x, 'y': goal_y, 'yaw': goal_yaw,
                 'yaw_deg': goal_yaw_deg},
        'robot_start': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        'footprint': {'half_length': 0.525, 'half_width': 0.245},
    }


def _fmt(values):
    return ' '.join(f'{float(v):.6f}' for v in values)


def build_sdf(meta: dict) -> str:
    sc = meta['scenario']
    height = float(sc['wall_height'])
    lines = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.10">',
        '  <world name="k9_doorway">',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <gravity>0 0 -9.8</gravity>',
        '    <light name="sun" type="directional">',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <diffuse>0.8 0.8 0.8 1</diffuse>',
        '      <specular>0.2 0.2 0.2 1</specular>',
        '      <direction>-0.5 0.1 -0.9</direction>',
        '      <cast_shadows>true</cast_shadows>',
        '    </light>',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="ground">',
        '        <collision name="collision">',
        '          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>',
        '        </collision>',
        '        <visual name="visual">',
        '          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>',
        '          <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '    <model name="doorway_walls">',
        '      <static>true</static>',
    ]

    for box in meta['boxes']:
        cx, cy = box['center']
        sx, sy = box['size']
        color = '0.78 0.48 0.20 1' if box['kind'] == 'door' else '0.62 0.65 0.70 1'
        lines.extend([
            f'      <link name="{box["name"]}">',
            f'        <pose>{_fmt([cx, cy, height / 2, 0.0, 0.0, box["yaw"]])}</pose>',
            '        <collision name="collision">',
            '          <geometry><box>',
            f'            <size>{_fmt([sx, sy, height])}</size>',
            '          </box></geometry>',
            '        </collision>',
            '        <visual name="visual">',
            '          <geometry><box>',
            f'            <size>{_fmt([sx, sy, height])}</size>',
            '          </box></geometry>',
            f'          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>',
            '        </visual>',
            '      </link>',
        ])

    lines.extend([
        '    </model>',
    ])
    if sc.get('follow_person'):
        lines.extend([
            '    <!-- Person-sized ground-truth follow target: visual + collision. -->',
            '    <model name="follow_target_person">',
            '      <static>true</static>',
            f'      <pose>{_fmt([sc.get("follow_person_x", 0.60), sc.get("follow_person_y", 0.55), 0.0, 0.0, 0.0, 0.0])}</pose>',
            '      <link name="body">',
            '        <collision name="torso_collision">',
            '          <pose>0 0 0.725 0 0 0</pose>',
            '          <geometry><cylinder><radius>0.25</radius><length>1.45</length></cylinder></geometry>',
            '        </collision>',
            '        <collision name="head_collision">',
            '          <pose>0 0 1.63 0 0 0</pose>',
            '          <geometry><sphere><radius>0.18</radius></sphere></geometry>',
            '        </collision>',
            '        <visual name="torso_visual">',
            '          <pose>0 0 0.725 0 0 0</pose>',
            '          <geometry><cylinder><radius>0.25</radius><length>1.45</length></cylinder></geometry>',
            '          <material><ambient>0.85 0.35 0.12 1</ambient><diffuse>0.95 0.42 0.15 1</diffuse></material>',
            '        </visual>',
            '        <visual name="head_visual">',
            '          <pose>0 0 1.63 0 0 0</pose>',
            '          <geometry><sphere><radius>0.18</radius></sphere></geometry>',
            '          <material><ambient>0.85 0.68 0.52 1</ambient><diffuse>0.96 0.80 0.65 1</diffuse></material>',
            '        </visual>',
            '      </link>',
            '    </model>',
        ])
    lines.extend([
        '    <!-- Visual-only marker at the generated goal; no collision. -->',
        '    <model name="goal_marker">',
        '      <static>true</static>',
        '      <pose>{}</pose>'.format(_fmt([
            meta['goal']['x'], meta['goal']['y'], 0.004, 0.0, 0.0,
            meta['goal']['yaw']
        ])),
        '      <link name="marker">',
        '        <visual name="visual">',
        '          <geometry><box><size>0.12 0.12 0.004</size></box></geometry>',
        '          <material><ambient>0.1 0.8 0.1 1</ambient><diffuse>0.1 0.8 0.1 1</diffuse></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '  </world>',
        '</sdf>',
    ])
    return '\n'.join(lines) + '\n'


def write_world(path: Path, scenario: Scenario) -> dict:
    meta = scenario_metadata(scenario)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    sdf = build_sdf(meta)
    ET.fromstring(sdf)  # fail early on malformed generated XML
    path.write_text(sdf)
    return meta


def _add_scenario_args(parser: argparse.ArgumentParser):
    parser.add_argument('--door-x', type=float, default=Scenario.door_x)
    parser.add_argument('--door-width', type=float, default=Scenario.door_width)
    parser.add_argument('--door-offset', type=float, default=Scenario.door_offset)
    parser.add_argument('--approach-angle-deg', type=float,
                        default=Scenario.approach_angle_deg)
    parser.add_argument('--corridor-width', type=float,
                        default=Scenario.corridor_width)
    parser.add_argument('--corridor-start-x', type=float,
                        default=Scenario.corridor_start_x)
    parser.add_argument('--corridor-end-margin', type=float,
                        default=Scenario.corridor_end_margin)
    parser.add_argument('--door-thickness', type=float,
                        default=Scenario.door_thickness)
    parser.add_argument('--corridor-thickness', type=float,
                        default=Scenario.corridor_thickness)
    parser.add_argument('--wall-height', type=float, default=Scenario.wall_height)
    parser.add_argument('--wall-half-span', type=float,
                        default=Scenario.wall_half_span)
    parser.add_argument('--goal-depth', type=float, default=Scenario.goal_depth)
    parser.add_argument('--goal-x', type=float, default=None)
    parser.add_argument('--goal-y', type=float, default=None)
    parser.add_argument('--goal-yaw-deg', type=float, default=None)


def scenario_from_namespace(args) -> Scenario:
    return Scenario(
        door_x=args.door_x,
        door_width=args.door_width,
        door_offset=args.door_offset,
        approach_angle_deg=args.approach_angle_deg,
        corridor_width=args.corridor_width,
        corridor_start_x=args.corridor_start_x,
        corridor_end_margin=args.corridor_end_margin,
        door_thickness=args.door_thickness,
        corridor_thickness=args.corridor_thickness,
        wall_height=args.wall_height,
        wall_half_span=args.wall_half_span,
        goal_depth=args.goal_depth,
        goal_x=args.goal_x,
        goal_y=args.goal_y,
        goal_yaw_deg=args.goal_yaw_deg,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', default='doorway.sdf',
                        help='SDF output path (default: doorway.sdf)')
    parser.add_argument('--metadata-out', default=None,
                        help='Optional JSON metadata output path')
    _add_scenario_args(parser)
    args = parser.parse_args()
    scenario = scenario_from_namespace(args)
    meta = write_world(Path(args.out), scenario)
    if args.metadata_out:
        Path(args.metadata_out).write_text(json.dumps(meta, indent=2) + '\n')
    print(json.dumps({
        'world': str(Path(args.out).resolve()),
        'goal': meta['goal'],
        'door_width': scenario.door_width,
        'door_offset': scenario.door_offset,
        'approach_angle_deg': scenario.approach_angle_deg,
    }, indent=2))


if __name__ == '__main__':
    main()
