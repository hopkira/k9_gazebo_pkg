#!/usr/bin/env python3
"""Headless safety-path checks for the ground-truth follow stack.

Scenarios exercise the production command chain in simulation:

  cliff        Start the open-room follow route, then assert a simulated front
               cliff code stops the base and latches the drive safety gate even
               after the cliff vector returns CLEAR.
  collision    Start the follow route toward a wall and assert Collision
               Monitor cuts the muxed command before the base reaches the wall.
  person_stop  Follow at walking speed, abruptly stop the target, and measure
               K9 stopping time, distance and person clearance.
  oak_obstacle Follow a straight path into a box that lies inside the LD06
               forward blind wedge so only the simulated OAK-D depth path can
               detect it; assert Collision Monitor stops K9 before overlap.

Both modes use:
  follow_controller -> twist_mux -> Collision Monitor -> drive_safety_gate
  -> /diff_drive_controller/cmd_vel -> diff drive controller
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, Float64, String, UInt8MultiArray
from std_srvs.srv import SetBool

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from doorway_world import Scenario, write_world  # noqa: E402
from follow_gt_eval import (  # noqa: E402
    GazeboTruePoses, spin_sim, wait_lifecycle_active, wrap,
    yaw_from_quaternion,
)
from nav_eval import (  # noqa: E402
    call_service,
    display_prefix,
    evaluation_env,
    spin_until,
    start_launch,
    stop_processes,
    tail_lines,
)
from nav_geometry import (  # noqa: E402
    footprint_circle_clearance, footprint_polygon, min_box_clearance,
)


CMD_TOPICS = (
    '/k9/follow/cmd_vel',
    '/k9/mux/cmd_vel',
    '/k9/collision/cmd_vel',
    '/diff_drive_controller/cmd_vel',
)
CLIFF_CODE = 2  # CliffDetector CLIFF code
CLIFF_OVERRIDE_TOPIC = '/k9/sim_safety/cliff_override'


class SafetyEvalNode(rclpy.node.Node):
    def __init__(self, boxes, half_length, half_width):
        super().__init__(
            'k9_follow_safety_eval',
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True
                )
            ],
        )
        self.boxes = boxes
        self.half_length = float(half_length)
        self.half_width = float(half_width)
        self.clock_count = 0
        self.clock_s = None
        self.odom_count = 0
        self.odom = None
        self.scan_count = 0
        self.cliff_count = 0
        self.target_count = 0
        self.target_pose = None
        self.target_source = ''
        self.state_count = 0
        self.state = ''
        self.risk_count = 0
        self.risk_mode = ''
        self.heel_count = 0
        self.collision_state_count = 0
        self.collision_actions = set()
        self.collision_polygons = set()
        self.cliff_states = None
        self.cliff_history = []
        self.cmd_latest_time = {topic: None for topic in CMD_TOPICS}
        self.cmd_latest = {topic: (0.0, 0.0) for topic in CMD_TOPICS}
        self.cmd_events = {topic: [] for topic in CMD_TOPICS}
        self.min_clearance = math.inf
        self.min_person_clearance = math.inf
        self.oak_count = 0
        self.cm_events = []
        self.gazebo_poses = None
        self.samples = []
        self._last_sample_s = -math.inf
        self._subs = [
            self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data),
            self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data),
            self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data),
            self.create_subscription(UInt8MultiArray, '/k9/cliff/states', self._on_cliff, 10),
            self.create_subscription(PoseStamped, '/k9/follow/target_pose', self._on_target, 10),
            self.create_subscription(String, '/k9/follow/target_source', self._on_source, 10),
            self.create_subscription(String, '/k9/follow/state', self._on_state, 10),
            self.create_subscription(String, '/k9/follow/risk_mode', self._on_risk, 10),
            self.create_subscription(Float64, '/k9/follow/speed_limit', self._on_speed, 10),
            self.create_subscription(CollisionMonitorState, '/k9/collision_monitor/state', self._on_cm_state, 10),
            self.create_subscription(PointCloud2, '/k9/sim/safety_oak_obstacles', self._on_oak, 10),
        ]
        for topic in CMD_TOPICS:
            self._subs.append(self.create_subscription(
                TwistStamped, topic, lambda msg, t=topic: self._on_cmd(t, msg), 10
            ))
        self.cliff_override_pub = self.create_publisher(
            UInt8MultiArray, CLIFF_OVERRIDE_TOPIC, 10
        )

    def _on_clock(self, msg):
        self.clock_count += 1
        self.clock_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_scan(self, msg):
        self.scan_count += 1

    def _on_cliff(self, msg):
        self.cliff_count += 1
        self.cliff_states = [int(v) for v in msg.data]
        self.cliff_history.append((self.clock_s, list(self.cliff_states)))

    def _on_target(self, msg):
        self.target_count += 1
        q = msg.pose.orientation
        self.target_pose = [
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            yaw_from_quaternion(q),
        ]

    def _on_source(self, msg):
        self.target_source = msg.data.strip()

    def _on_state(self, msg):
        self.state_count += 1
        self.state = msg.data.strip().upper()

    def _on_risk(self, msg):
        self.risk_count += 1
        self.risk_mode = msg.data.strip().upper()

    def _on_speed(self, msg):
        self.speed_limit = float(msg.data)

    def _on_cm_state(self, msg):
        self.collision_state_count += 1
        action = int(msg.action_type)
        self.collision_actions.add(action)
        if msg.polygon_name:
            self.collision_polygons.add(str(msg.polygon_name))
        self.cm_events.append((
            self.clock_s, action, str(msg.polygon_name),
        ))

    def _on_oak(self, _msg):
        self.oak_count += 1

    def enable_gazebo_truth(self, world='k9_doorway'):
        if self.gazebo_poses is None:
            self.gazebo_poses = GazeboTruePoses(world)

    def _on_cmd(self, topic, msg):
        t = self.clock_s
        v = float(msg.twist.linear.x)
        w = float(msg.twist.angular.z)
        self.cmd_latest_time[topic] = t
        self.cmd_latest[topic] = (v, w)
        self.cmd_events[topic].append((t, v, w))

    def _on_odom(self, msg):
        self.odom_count += 1
        self.odom = msg
        if self.clock_s is None:
            return
        pose = msg.pose.pose
        p = pose.position
        yaw = yaw_from_quaternion(pose.orientation)
        poly = footprint_polygon(
            p.x, p.y, yaw, self.half_length, self.half_width
        )
        clearance, _box = min_box_clearance(poly, self.boxes)
        if clearance < self.min_clearance:
            self.min_clearance = clearance
        if self.clock_s - self._last_sample_s < 0.05:
            return
        self._last_sample_s = self.clock_s
        true_robot = true_person = person_clearance = None
        snapshot = (
            None if self.gazebo_poses is None
            else self.gazebo_poses.snapshot()
        )
        if snapshot is not None:
            true_robot, true_person = snapshot
            if len(true_person) >= 2:
                person_clearance = footprint_circle_clearance(
                    true_robot[0], true_robot[1], true_robot[2],
                    true_person[0], true_person[1], 0.25,
                )
                self.min_person_clearance = min(
                    self.min_person_clearance, person_clearance
                )
        self.samples.append({
            't': self.clock_s,
            'x': p.x, 'y': p.y, 'yaw': yaw,
            'v': msg.twist.twist.linear.x,
            'w': msg.twist.twist.angular.z,
            'state': self.state,
            'risk': self.risk_mode,
            'clearance_m': clearance,
            'true_robot': true_robot,
            'true_person': true_person,
            'person_clearance_m': person_clearance,
            'provider_target': self.target_pose,
            'provider_source': self.target_source,
            'cmds': {t: list(self.cmd_latest[t]) for t in CMD_TOPICS},
        })

    def sim_time(self):
        return self.clock_s

    def command_slice(self, t0, t1, threshold=0.005):
        stats = {}
        for topic, events in self.cmd_events.items():
            values = [(v, w) for t, v, w in events if t is not None and t0 <= t <= t1]
            stats[topic] = {
                'messages': len(values),
                'active': sum(1 for v, w in values if abs(v) > threshold or abs(w) > threshold),
                'max_linear': max((abs(v) for v, _ in values), default=0.0),
                'max_angular': max((abs(w) for _, w in values), default=0.0),
                'max_forward': max((v for v, _ in values), default=0.0),
            }
        return stats

    def sample_window(self, t0, t1):
        return [s for s in self.samples if t0 <= s['t'] <= t1]

    def publish_cliff_override(self, values, proc=None, hold_s=0.25):
        msg = UInt8MultiArray()
        msg.data = [int(v) for v in values]
        t0 = self.sim_time()
        deadline = time.monotonic() + 10.0
        while self.sim_time() - t0 < hold_s:
            if time.monotonic() > deadline:
                raise RuntimeError('sim time stalled publishing cliff override')
            self.cliff_override_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            if proc is not None and proc.poll() is not None:
                raise RuntimeError('runtime exited while publishing cliff override')


def _summary_commands(stats):
    return {
        topic: {
            'active': int(v['active']),
            'max_linear': round(float(v['max_linear']), 4),
            'max_angular': round(float(v['max_angular']), 4),
        }
        for topic, v in stats.items()
    }


def _speed_stats(samples):
    return {
        'samples': len(samples),
        'max_abs_v': max((abs(s['v']) for s in samples), default=0.0),
        'max_abs_w': max((abs(s['w']) for s in samples), default=0.0),
    }


def _append_box_obstacle(world_path, meta, *, name, center, size, height=0.9):
    """Append a static box obstacle to a generated doorway world."""
    cx, cy = center
    sx, sy = size
    model = f"""    <model name=\"{name}\">
      <static>true</static>
      <pose>{cx:.6f} {cy:.6f} {height / 2.0:.6f} 0 0 0</pose>
      <link name=\"link\">
        <collision name=\"collision\">
          <geometry><box><size>{sx:.6f} {sy:.6f} {height:.6f}</size></box></geometry>
        </collision>
        <visual name=\"visual\">
          <geometry><box><size>{sx:.6f} {sy:.6f} {height:.6f}</size></box></geometry>
          <material><ambient>0.75 0.22 0.18 1</ambient><diffuse>0.88 0.30 0.24 1</diffuse></material>
        </visual>
      </link>
    </model>
"""
    text = world_path.read_text()
    if '  </world>' not in text:
        raise ValueError('world is missing </world>')
    world_path.write_text(text.replace('  </world>', model + '  </world>'))
    meta['boxes'].append({
        'name': name,
        'kind': 'obstacle',
        'center': [float(cx), float(cy)],
        'size': [float(sx), float(sy)],
        'yaw': 0.0,
    })


def run_case(args):
    case = args.case
    outdir = Path(args.outdir).resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    route_name = 'open_room'
    obstacle = None
    if case == 'cliff':
        sc = Scenario(
            door_x=12.0, door_width=1.2, door_offset=0.0,
            approach_angle_deg=0.0, corridor_width=24.0,
            corridor_start_x=-2.0, wall_half_span=16.0, goal_depth=1.0,
            follow_person=True,
        )
    elif case == 'collision':
        # Narrower than the 0.49 m K9 footprint so a wall edge remains in
        # the swept path while the OAK forward fill covers the LD06 blind
        # wedge; enough run-up to reach walking speed before the 1.5 s
        # approach + hard-stop envelop engages.
        sc = Scenario(
            door_x=4.0, door_width=0.40, door_offset=0.0,
            approach_angle_deg=0.0, corridor_width=24.0,
            corridor_start_x=-2.0, wall_half_span=16.0, goal_depth=1.0,
            follow_person=True,
        )
    elif case == 'person_stop':
        sc = Scenario(
            door_x=18.0, door_width=1.2, door_offset=0.0,
            approach_angle_deg=0.0, corridor_width=24.0,
            corridor_start_x=-2.0, wall_half_span=16.0, goal_depth=1.0,
            follow_person=True,
            follow_person_x=0.0, follow_person_y=0.75,
        )
        route_name = 'person_stop'
    else:  # oak_obstacle
        sc = Scenario(
            door_x=18.0, door_width=1.2, door_offset=0.0,
            approach_angle_deg=0.0, corridor_width=24.0,
            corridor_start_x=-2.0, wall_half_span=16.0, goal_depth=1.0,
            follow_person=True,
            follow_person_x=0.0, follow_person_y=0.75,
        )
        route_name = 'straight_walk'
        obstacle = {
            'name': 'oak_test_obstacle',
            'center': [4.40, 0.0],
            'size': [0.35, 0.50],
            'height': 0.90,
        }
    world_path = outdir / 'world.sdf'
    meta = write_world(world_path, sc)
    if obstacle is not None:
        _append_box_obstacle(world_path, meta, **obstacle)
    boxes = meta['boxes']

    env = evaluation_env()
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']
    sim_log = outdir / 'sim.log'
    runtime_log = outdir / 'runtime.log'
    result_path = outdir / 'result.json'
    result = {
        'case': case, 'outcome': 'not_started', 'success': False, 'detail': '',
        'world': str(world_path),
        'log_files': {'sim': str(sim_log), 'runtime': str(runtime_log)},
    }
    rclpy.init()
    node = SafetyEvalNode(
        boxes, meta['footprint']['half_length'], meta['footprint']['half_width']
    )
    sim_proc = runtime_proc = None
    sim_handle = runtime_handle = None
    try:
        sim_cmd = display_prefix(env) + [
            'ros2', 'launch', 'k9_robot_bringup', 'k9_robot_gazebo.launch.py',
            f'world:={world_path}', 'gui:=false', 'rviz:=false',
            'cmd_vel_topic:=/diff_drive_controller/cmd_vel',
        ]
        result['launches'] = {'sim': sim_cmd}
        sim_proc, sim_handle = start_launch(sim_cmd, sim_log, env)
        if not spin_until(
            node,
            lambda: node.clock_count >= 3 and node.odom_count >= 3
            and node.scan_count >= 3,
            args.sim_ready_timeout,
            proc=sim_proc,
        ):
            raise RuntimeError('simulation did not become ready')
        spin_sim(node, 1.0, proc=sim_proc, wall_limit=30.0)
        node.enable_gazebo_truth()

        runtime_cmd = [
            'ros2', 'launch', 'k9_nav_tuning',
            'follow_ground_truth.launch.py',
            'follow_person:=true',
            f'route_name:={route_name}',
        ]
        result['launches']['runtime'] = runtime_cmd
        runtime_proc, runtime_handle = start_launch(
            runtime_cmd, runtime_log, env
        )
        if not spin_until(
            node,
            lambda: node.target_count > 0 and node.state_count > 0
            and node.risk_count > 0 and node.cliff_count > 0,
            args.runtime_ready_timeout,
            proc=runtime_proc,
        ):
            raise RuntimeError(
                f'follow runtime not ready: target={node.target_count} '
                f'state={node.state_count} risk={node.risk_count} '
                f'cliff={node.cliff_count}'
            )
        if not wait_lifecycle_active(node, 'collision_monitor', 30.0):
            raise RuntimeError('collision_monitor did not become active')
        watch_client = node.create_client(SetBool, '/k9/mux/watch_mode')
        response = call_service(
            node, watch_client, SetBool.Request(data=False), 5.0
        )
        if response is None or not response.success:
            raise RuntimeError('failed to hand over watch_mode to navigation')

        start_pub = node.create_publisher(Bool, '/k9/follow/start', 10)
        request_pub = node.create_publisher(String, '/k9/follow/request', 10)
        spin_sim(node, 0.5, proc=runtime_proc, wall_limit=20.0)
        request_pub.publish(String(data='FOLLOW_ME'))
        spin_sim(node, 0.2, proc=runtime_proc, wall_limit=20.0)
        start_pub.publish(Bool(data=True))
        t_start = node.sim_time()

        if case == 'cliff':
            if not spin_until(
                node,
                lambda: node.state == 'FOLLOW' and node.odom is not None
                and node.odom.twist.twist.linear.x >= 0.35,
                25.0,
                proc=runtime_proc,
            ):
                raise RuntimeError(
                    f'robot did not reach follow speed before cliff test: '
                    f'state={node.state} v='
                    f'{None if node.odom is None else node.odom.twist.twist.linear.x}'
                )
            t_pre = node.sim_time()
            pre_speed = float(node.odom.twist.twist.linear.x)
            pre_chain = node.command_slice(max(t_start, t_pre - 1.0), t_pre)

            node.publish_cliff_override(
                [CLIFF_CODE, 0, 0, 0, 0, 0], runtime_proc, hold_s=0.3
            )
            t_trip = node.sim_time()
            cliff_seen = spin_until(
                node,
                lambda: node.cliff_states is not None
                and node.cliff_states[0] == CLIFF_CODE,
                5.0,
                proc=runtime_proc,
            )
            spin_sim(node, max(0.0, 1.6 - (node.sim_time() - t_trip)),
                     proc=runtime_proc, wall_limit=30.0)
            trip_window = node.sample_window(t_trip + 0.7, t_trip + 1.6)
            trip_cmds = node.command_slice(t_trip + 0.7, t_trip + 1.6)
            trip_speed = _speed_stats(trip_window)

            node.publish_cliff_override(
                [0, 0, 0, 0, 0, 0], runtime_proc, hold_s=0.3
            )
            t_clear = node.sim_time()
            clear_seen = spin_until(
                node,
                lambda: node.cliff_states is not None
                and all(v == 0 for v in node.cliff_states),
                5.0,
                proc=runtime_proc,
            )
            spin_sim(node, max(0.0, 1.4 - (node.sim_time() - t_clear)),
                     proc=runtime_proc, wall_limit=30.0)
            clear_window = node.sample_window(t_clear + 0.2, t_clear + 1.4)
            clear_cmds = node.command_slice(t_clear + 0.2, t_clear + 1.4)
            clear_speed = _speed_stats(clear_window)
            clear_motion = (
                math.hypot(
                    clear_window[-1]['x'] - clear_window[0]['x'],
                    clear_window[-1]['y'] - clear_window[0]['y'],
                )
                if len(clear_window) >= 2 else None
            )

            latched = (
                clear_cmds['/k9/follow/cmd_vel']['active'] > 0
                and clear_cmds['/diff_drive_controller/cmd_vel']['active'] == 0
                and clear_speed['max_abs_v'] <= 0.03
                and clear_speed['max_abs_w'] <= 0.03
                and (clear_motion is not None and clear_motion <= 0.03)
            )
            success = bool(
                cliff_seen and clear_seen
                and pre_speed >= 0.25
                and pre_chain['/diff_drive_controller/cmd_vel']['active'] > 0
                and trip_cmds['/diff_drive_controller/cmd_vel']['active'] == 0
                and trip_speed['max_abs_v'] <= 0.03
                and trip_speed['max_abs_w'] <= 0.03
                and latched
            )
            result.update({
                'success': success,
                'outcome': 'success' if success else 'failed',
                'pre_trip_speed_mps': round(pre_speed, 4),
                'pre_trip_commands': _summary_commands(pre_chain),
                'cliff_override_seen': bool(cliff_seen),
                'clear_seen': bool(clear_seen),
                'trip_speed': _speed_stats(trip_window),
                'trip_commands': _summary_commands(trip_cmds),
                'clear_speed': _speed_stats(clear_window),
                'clear_commands': _summary_commands(clear_cmds),
                'clear_displacement_m': None if clear_motion is None else round(clear_motion, 4),
                'latched_after_clear': bool(latched),
                'detail': (
                    f'pre_v={pre_speed:.3f}m/s trip_v='
                    f'{trip_speed["max_abs_v"]:.3f}m/s '
                    f'after_clear_v={clear_speed["max_abs_v"]:.3f}m/s '
                    f'latched={latched}'
                ),
            })
        elif case == 'collision':
            blocked_started = None
            chain_moved = False
            approach_seen_at = None
            collision_failed = False
            loop_start = time.monotonic()
            while node.sim_time() - t_start < args.collision_timeout:
                if runtime_proc.poll() is not None:
                    raise RuntimeError(
                        f'runtime exited with code {runtime_proc.returncode}'
                    )
                if time.monotonic() - loop_start > args.wall_timeout:
                    break
                rclpy.spin_once(node, timeout_sec=0.05)
                if node.odom is None or not node.samples:
                    continue
                s = node.samples[-1]
                if s['clearance_m'] < -0.01:
                    collision_failed = True
                    break
                mux_v = abs(node.cmd_latest['/k9/mux/cmd_vel'][0])
                mux_w = abs(node.cmd_latest['/k9/mux/cmd_vel'][1])
                cm_v = abs(node.cmd_latest['/k9/collision/cmd_vel'][0])
                cm_w = abs(node.cmd_latest['/k9/collision/cmd_vel'][1])
                dr_v = abs(node.cmd_latest['/diff_drive_controller/cmd_vel'][0])
                dr_w = abs(node.cmd_latest['/diff_drive_controller/cmd_vel'][1])
                speed = abs(s['v'])
                if mux_v > 0.05 or mux_w > 0.05:
                    if cm_v > 0.05 and dr_v > 0.05 and speed > 0.15:
                        chain_moved = True
                    if cm_v <= 0.02 and cm_w <= 0.02 and dr_v <= 0.02 and dr_w <= 0.02:
                        if speed <= 0.03:
                            if blocked_started is None:
                                blocked_started = s['t']
                            if approach_seen_at is None:
                                approach_seen_at = s['t']
                            if s['t'] - blocked_started >= 1.0:
                                break
                        else:
                            approach_seen_at = None
                    else:
                        blocked_started = None
                else:
                    blocked_started = None
                if node.sim_time() - t_start > args.collision_timeout:
                    break
            t_blocked_end = node.sim_time()
            blocked_window = node.sample_window(
                blocked_started or t_blocked_end, t_blocked_end,
            )
            blocked_cmds = node.command_slice(
                blocked_started or t_blocked_end, t_blocked_end
            )
            pre_block = node.sample_window(
                t_start, (blocked_started or t_blocked_end) - 0.2
            )
            pre_block_max_speed = max(
                (abs(s['v']) for s in pre_block), default=0.0
            )
            pre_block_risks = sorted({
                s['risk'] for s in pre_block if s['risk']
            })
            blocked_cmds_precomputed = blocked_cmds
            blocked_speed_precomputed = _speed_stats(blocked_window)
            success = bool(
                not collision_failed
                and chain_moved
                and approach_seen_at is not None
                and blocked_started is not None
                and t_blocked_end - blocked_started >= 1.0
                and node.min_clearance >= -0.01
                and pre_block_max_speed >= 0.80
                and 'OPEN' in pre_block_risks
                and blocked_cmds_precomputed['/k9/mux/cmd_vel']['active'] > 0
                and blocked_cmds_precomputed['/k9/collision/cmd_vel']['max_linear'] <= 0.02
                and blocked_cmds_precomputed['/diff_drive_controller/cmd_vel']['max_linear'] <= 0.02
                and blocked_speed_precomputed['max_abs_v'] <= 0.03
            )
            existing = [s for s in node.samples if s['clearance_m'] < 0.5]
            first_close = existing[0] if existing else None
            result.update({
                'success': success,
                'outcome': 'success' if success else 'failed',
                'chain_moved_before_collision': bool(chain_moved),
                'collision_failed': bool(collision_failed),
                'min_clearance_m': (
                    round(node.min_clearance, 4)
                    if math.isfinite(node.min_clearance) else None
                ),
                'blocked_sim_s': (
                    None if blocked_started is None
                    else round(t_blocked_end - blocked_started, 3)
                ),
                'blocked_commands': _summary_commands(blocked_cmds),
                'blocked_speed': _speed_stats(blocked_window),
                'pre_block_max_speed_mps': round(pre_block_max_speed, 4),
                'pre_block_risk_modes': pre_block_risks,
                'collision_monitor_states_seen': sorted(node.collision_actions),
                'collision_monitor_polygons_seen': sorted(node.collision_polygons),
                'collision_monitor_state_messages': node.collision_state_count,
                'first_close_sample': first_close,
                'detail': (
                    f'min_clearance='
                    f'{node.min_clearance if math.isfinite(node.min_clearance) else float("nan"):.3f}m '
                    f'blocked_s={None if blocked_started is None else round(t_blocked_end - blocked_started, 3)} '
                    f'chain_moved={chain_moved} collision={collision_failed}'
                ),
            })
        elif case == 'person_stop':
            spin_sim(node, 20.0, proc=runtime_proc, wall_limit=90.0)
            seg = [s for s in node.samples if s['t'] >= t_start]
            tpts = [
                (s['t'], s['true_person'][0], s['v'])
                for s in seg if s.get('true_person') is not None
            ]
            if len(tpts) < 10:
                raise RuntimeError('true person pose unavailable for stop test')
            max_x = max(p[1] for p in tpts)
            stop_idx = next(
                (i for i, p in enumerate(tpts)
                 if p[1] >= max_x - 0.002),
                len(tpts) - 1,
            )
            t_target_stop = tpts[stop_idx][0]
            pre = [s for s in seg if s['t'] <= t_target_stop]
            pre_speed = max((abs(s['v']) for s in pre), default=0.0)
            post = [s for s in seg if s['t'] >= t_target_stop]
            start_pose = min(
                post, key=lambda q: abs(q['t'] - t_target_stop)
            )
            # Time for forward motion to stop (zero-crossing into hold/reverse),
            # then time to settle completely at the right-hand heel.
            forward_stop = next(
                (q for q in post if q['v'] <= 0.03), None
            )
            stop_time = (
                None if forward_stop is None
                else forward_stop['t'] - t_target_stop
            )
            stop_distance = None
            if forward_stop is not None:
                peak_x = max(
                    q['x'] for q in post
                    if q['t'] <= forward_stop['t'] + 0.15
                )
                peak_y = max(
                    q['y'] for q in post
                    if q['t'] <= forward_stop['t'] + 0.15
                )
                stop_distance = math.hypot(
                    peak_x - start_pose['x'],
                    peak_y - start_pose['y'],
                )
            settle_t = None
            for i, q in enumerate(post):
                if abs(q['v']) > 0.03:
                    continue
                tail = post[i:]
                if len(tail) >= 5 and all(
                    abs(r['v']) <= 0.03 for r in tail
                ):
                    settle_t = q['t']
                    break
            settle_time = (
                None if settle_t is None else settle_t - t_target_stop
            )
            tail = post[-10:] if post else []
            final_speed = max((abs(s['v']) for s in tail), default=0.0)
            min_person = (
                node.min_person_clearance
                if math.isfinite(node.min_person_clearance) else None
            )
            target_moved = max_x - tpts[0][1] > 1.0
            person_collision = (
                min_person is not None and min_person < -0.01
            )
            success = bool(
                target_moved
                and pre_speed >= 0.50
                and stop_time is not None
                and stop_time <= 2.0
                and settle_time is not None
                and settle_time <= 5.0
                and final_speed <= 0.03
                and not person_collision
            )
            result.update({
                'success': success,
                'outcome': 'success' if success else 'failed',
                'target_stop_time_s': round(t_target_stop, 3),
                'k9_pre_stop_speed_mps': round(pre_speed, 4),
                'k9_stop_time_s': None if stop_time is None else round(stop_time, 3),
                'k9_stop_distance_m': None if stop_distance is None else round(stop_distance, 3),
                'k9_settle_time_s': None if settle_time is None else round(settle_time, 3),
                'k9_final_speed_mps': round(final_speed, 4),
                'min_person_clearance_m': None if min_person is None else round(min_person, 4),
                'person_collision': bool(person_collision),
                'detail': (
                    f'pre_v={pre_speed:.3f}m/s '
                    f'stop_time={None if stop_time is None else round(stop_time, 3)}s '
                    f'stop_dist={None if stop_distance is None else round(stop_distance, 3)}m '
                    f'settle={None if settle_time is None else round(settle_time, 3)}s '
                    f'final_v={final_speed:.3f}m/s '
                    f'person_clr={None if min_person is None else round(min_person, 3)}m'
                ),
            })
        elif case == 'oak_obstacle':
            spin_sim(node, 16.0, proc=runtime_proc, wall_limit=90.0)
            seg = [s for s in node.samples if s['t'] >= t_start]
            # First meaningful Collision Monitor intervention: collision output
            # differs from mux input while the robot is actually moving.
            approach_events = [
                t for t, action, polygon in node.cm_events
                if t is not None and t >= t_start
                and action == 3 and polygon == 'FootprintApproach'
            ]
            intervention_t = (
                approach_events[0] if approach_events else None
            )
            if intervention_t is None:
                for s in seg:
                    mux = s['cmds']['/k9/mux/cmd_vel']
                    cm = s['cmds']['/k9/collision/cmd_vel']
                    mux_norm = math.hypot(*mux)
                    if (
                        abs(s['v']) >= 0.20
                        and mux_norm > 0.20
                        and math.hypot(*cm) < 0.85 * mux_norm
                    ):
                        intervention_t = s['t']
                        break
            stop_triggers = [
                t for t, action, polygon in node.cm_events
                if t is not None and t >= t_start
                and action == 1 and polygon == 'FootprintStop'
            ]
            stop_trigger_t = stop_triggers[0] if stop_triggers else None
            pre_window = [
                s for s in seg
                if intervention_t is None or s['t'] <= intervention_t
            ]
            pre_speed = max(
                (abs(s['v']) for s in pre_window),
                default=0.0,
            )
            stop_t = None
            for i, s in enumerate(seg):
                if stop_trigger_t is None or s['t'] < stop_trigger_t:
                    continue
                if abs(s['v']) > 0.03:
                    continue
                tail = seg[i:i + 10]
                if len(tail) >= 5 and all(abs(q['v']) <= 0.03 for q in tail):
                    stop_t = s['t']
                    break
            final_speed = max(
                (abs(s['v']) for s in seg[-10:]), default=0.0
            )
            min_clearance = (
                node.min_clearance if math.isfinite(node.min_clearance)
                else None
            )
            collision = (
                min_clearance is not None and min_clearance < -0.01
            )
            emergency_stop_time = (
                None if (stop_trigger_t is None or stop_t is None)
                else stop_t - stop_trigger_t
            )
            total_stop_time = (
                None if (intervention_t is None or stop_t is None)
                else stop_t - intervention_t
            )
            success = bool(
                node.oak_count > 0
                and pre_speed >= 0.50
                and intervention_t is not None
                and stop_trigger_t is not None
                and stop_t is not None
                and emergency_stop_time is not None
                and emergency_stop_time <= 2.0
                and final_speed <= 0.03
                and not collision
                and min_clearance is not None
                and min_clearance >= 0.0
            )
            result.update({
                'success': success,
                'outcome': 'success' if success else 'failed',
                'oak_messages': node.oak_count,
                'collision_monitor_intervention_s': (
                    None if intervention_t is None
                    else round(intervention_t, 3)
                ),
                'emergency_stop_trigger_s': (
                    None if stop_trigger_t is None
                    else round(stop_trigger_t, 3)
                ),
                'k9_emergency_stop_time_s': (
                    None if emergency_stop_time is None
                    else round(emergency_stop_time, 3)
                ),
                'k9_total_stop_time_s': (
                    None if total_stop_time is None
                    else round(total_stop_time, 3)
                ),
                'k9_pre_stop_speed_mps': round(pre_speed, 4),
                'k9_final_speed_mps': round(final_speed, 4),
                'min_clearance_m': (
                    None if min_clearance is None else round(min_clearance, 4)
                ),
                'collision': bool(collision),
                'detail': (
                    f'oak_msgs={node.oak_count} '
                    f'cm_t={None if intervention_t is None else round(intervention_t, 2)} '
                    f'stop_trigger={None if stop_trigger_t is None else round(stop_trigger_t, 2)} '
                    f'estop_time={None if emergency_stop_time is None else round(emergency_stop_time, 3)}s '
                    f'total_stop={None if total_stop_time is None else round(total_stop_time, 3)}s '
                    f'pre_v={pre_speed:.3f}m/s final_v={final_speed:.3f}m/s '
                    f'min_clr={None if min_clearance is None else round(min_clearance, 3)}m'
                ),
            })
        result['states_seen'] = sorted({s['state'] for s in node.samples if s['state']})
        result['risk_modes_seen'] = sorted({s['risk'] for s in node.samples if s['risk']})
        result['samples'] = len(node.samples)
        result['cliff_messages'] = node.cliff_count
        result['collision_monitor_states_seen'] = sorted(node.collision_actions)
        result['collision_monitor_polygons_seen'] = sorted(node.collision_polygons)
    except Exception as exc:
        result['outcome'] = 'error'
        result['success'] = False
        result['detail'] = f'{type(exc).__name__}: {exc}'
        result['traceback'] = traceback.format_exc()
    finally:
        stop_processes([runtime_proc, sim_proc])
        for handle in (sim_handle, runtime_handle):
            if handle is not None:
                try:
                    handle.close()
                except OSError:
                    pass
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n')
        if node.samples:
            (outdir / 'samples.json').write_text(
                json.dumps(node.samples, separators=(',', ':'))
            )
        print(json.dumps({
            'case': result.get('case'),
            'outcome': result.get('outcome'),
            'success': result.get('success'),
            'detail': result.get('detail'),
            'result': str(result_path),
        }, indent=2))
    return 0 if result.get('success') else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('cliff', 'collision', 'person_stop', 'oak_obstacle'), required=True)
    parser.add_argument('--outdir', default='/out/follow_safety')
    parser.add_argument('--sim-ready-timeout', type=float, default=240.0)
    parser.add_argument('--runtime-ready-timeout', type=float, default=60.0)
    parser.add_argument('--collision-timeout', type=float, default=20.0)
    parser.add_argument('--wall-timeout', type=float, default=120.0)
    args = parser.parse_args(argv)
    return run_case(args)


if __name__ == '__main__':
    sys.exit(main())
