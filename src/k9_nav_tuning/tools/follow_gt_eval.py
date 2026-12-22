#!/usr/bin/env python3
"""End-to-end ground-truth follow evaluation in the open-room Gazebo world.

Starts the simulation with its drive command path configured for the full
safety chain, then starts the sensor-derived follow runtime stack:
  follow_target_sim -> /k9/uwb/ranges -> uwb_position_node
  -> follow_target_provider + /scan + /odom -> /k9/follow/target_pose
  -> k9_bt FollowMeManager -> follow_controller
  -> twist_mux -> Collision Monitor -> drive_safety_gate -> diff drive.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import traceback
from pathlib import Path

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float64, String, UInt8MultiArray
from std_srvs.srv import SetBool
from lifecycle_msgs.srv import GetState
from diagnostic_msgs.msg import DiagnosticArray
from k9_interfaces_pkg.msg import UwbRanges
from rclpy.qos import qos_profile_sensor_data

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from doorway_world import Scenario, write_world  # noqa: E402
from nav_eval import (  # noqa: E402
    call_service,
    display_prefix,
    evaluation_env,
    spin_until,
    start_launch,
    stop_processes,
    tail_lines,
)
from follow_scenario import FollowRoute, heel_pose, route_for_name, world_to_base  # noqa: E402
from nav_geometry import footprint_circle_clearance  # noqa: E402

PERSON_RADIUS_M = 0.25
GAZEBO_ROBOT_MODEL = 'k9_robot'
GAZEBO_PERSON_MODEL = 'follow_target_person'


class GazeboTruePoses:
    """Thread-safe latest Gazebo world poses for robot and person models."""

    def __init__(self, world: str = 'k9_doorway') -> None:
        self._lock = threading.Lock()
        self._poses = {}
        self._node = None
        import gz.transport as gz_transport
        from gz.msgs.pose_v_pb2 import Pose_V as GazeboPoseV
        self._node = gz_transport.Node()
        self._node.subscribe(
            GazeboPoseV,
            f'/world/{world}/pose/info',
            self._on_pose_info,
        )

    def _on_pose_info(self, msg) -> None:
        found = {}
        for pose in msg.pose:
            if pose.name in (GAZEBO_ROBOT_MODEL, GAZEBO_PERSON_MODEL):
                found[pose.name] = (
                    float(pose.position.x),
                    float(pose.position.y),
                    yaw_from_quaternion(pose.orientation),
                )
        if not found:
            return
        with self._lock:
            self._poses.update(found)

    def snapshot(self):
        with self._lock:
            robot = self._poses.get(GAZEBO_ROBOT_MODEL)
            person = self._poses.get(GAZEBO_PERSON_MODEL)
        if robot is None or person is None:
            return None
        return robot, person


def yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class FollowEvalNode(rclpy.node.Node):
    def __init__(self, gazebo_world: str = 'k9_doorway') -> None:
        super().__init__(
            'k9_follow_gt_eval',
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True
                )
            ],
        )
        self.gazebo_world = gazebo_world
        self.gazebo_poses = None
        self.odom_drift_min_m = math.inf
        self.odom_drift_max_m = 0.0
        self.odom_yaw_drift_max_rad = 0.0
        self.true_pose_samples = 0
        self.clock_count = 0
        self.clock_s = None
        self.odom_count = 0
        self.odom = None
        self.scan_count = 0
        self.cliff_count = 0
        self.target_count = 0
        self.target = None
        self.target_source_count = 0
        self.target_source = ''
        self.target_velocity = None
        self.uwb_tag_count = 0
        self.uwb_tag = None
        self.uwb_range_count = 0
        self.uwb_diag_counts = {}
        self.uwb_blocks = []
        self.person_clearance_min = math.inf
        self.person_clearance_sample = None
        self.heel_count = 0
        self.heel = None
        self.state_count = 0
        self.state = ''
        self.risk_count = 0
        self.risk_mode = ''
        self.speed_limit = 0.0
        self.cmd_counts = {
            '/k9/follow/cmd_vel': 0,
            '/k9/mux/cmd_vel': 0,
            '/k9/collision/cmd_vel': 0,
            '/diff_drive_controller/cmd_vel': 0,
        }
        self.cmd_nonzero = {key: 0 for key in self.cmd_counts}
        self.cmd_nonzero_angular = {key: 0 for key in self.cmd_counts}
        self.max_cmd_linear = {key: 0.0 for key in self.cmd_counts}
        self.samples = []
        self.states_seen = set()
        self.risk_seen = set()
        self._subs = [
            self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data),
            self.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data),
            self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data),
            self.create_subscription(UInt8MultiArray, '/k9/cliff/states', self._cliff, 10),
            self.create_subscription(PoseStamped, '/k9/follow/target_pose', self._target, 10),
            self.create_subscription(PoseStamped, '/k9/follow/heel_goal', self._heel, 10),
            self.create_subscription(String, '/k9/follow/state', self._state, 10),
            self.create_subscription(String, '/k9/follow/risk_mode', self._risk, 10),
            self.create_subscription(Float64, '/k9/follow/speed_limit', self._speed, 10),
            self.create_subscription(
                String, '/k9/follow/target_source', self._target_source, 10
            ),
            self.create_subscription(
                TwistStamped, '/k9/follow/target_velocity',
                self._target_velocity, 10
            ),
            self.create_subscription(
                PointStamped, '/k9/uwb/tag_position', self._uwb_tag, 10
            ),
            self.create_subscription(
                DiagnosticArray, '/k9/uwb/diagnostics', self._uwb_diag, 10
            ),
            self.create_subscription(
                UwbRanges, '/k9/uwb/ranges', self._uwb_ranges, 10
            ),
        ]
        for topic in self.cmd_counts:
            self._subs.append(self.create_subscription(
                TwistStamped, topic, lambda m, t=topic: self._cmd(t, m), 10
            ))

    def enable_gazebo_truth(self):
        if self.gazebo_poses is not None:
            return
        try:
            self.gazebo_poses = GazeboTruePoses(self.gazebo_world)
        except ImportError as exc:
            raise RuntimeError(
                'ground-truth evaluation requires Gazebo Python transport'
            ) from exc

    def _on_clock(self, msg):
        self.clock_count += 1
        self.clock_s = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _odom(self, msg):
        self.odom_count += 1
        self.odom = msg
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        speed = msg.twist.twist.linear.x
        if self.clock_s is None or not math.isfinite(yaw):
            return
        # Ground-truth relative geometry comes from true Gazebo poses of K9
        # and the person model. Wheel odometry is only a drift diagnostic.
        snapshot = (
            None if self.gazebo_poses is None
            else self.gazebo_poses.snapshot()
        )
        true_robot = true_person = None
        tdist = None
        rel_x = rel_y = None
        person_clearance = None
        heel_error = None
        yaw_error = None
        odom_drift_m = None
        odom_yaw_drift = None
        provider_target = None
        provider_target_error = None
        provider_yaw_error = None
        uwb_tag_error = None
        if snapshot is not None:
            true_robot, true_person = snapshot
            rx, ry, ryaw = true_robot
            px, py, pyaw = true_person
            self.true_pose_samples += 1
            rel_x, rel_y = world_to_base(px, py, rx, ry, ryaw)
            tdist = math.hypot(rel_x, rel_y)
            person_clearance = footprint_circle_clearance(
                rx, ry, ryaw, px, py, PERSON_RADIUS_M
            )
            hx, hy, hyaw = heel_pose(px, py, pyaw)
            heel_error = math.hypot(hx - rx, hy - ry)
            yaw_error = wrap(hyaw - ryaw)
            odom_drift_m = math.hypot(p.x - rx, p.y - ry)
            odom_yaw_drift = wrap(yaw - ryaw)
            self.odom_drift_min_m = min(self.odom_drift_min_m, odom_drift_m)
            self.odom_drift_max_m = max(self.odom_drift_max_m, odom_drift_m)
            self.odom_yaw_drift_max_rad = max(
                self.odom_yaw_drift_max_rad, abs(odom_yaw_drift)
            )
            if self.target is not None:
                pp = self.target.pose.position
                pq = self.target.pose.orientation
                provider_target = (
                    float(pp.x), float(pp.y),
                    yaw_from_quaternion(pq),
                )
                # Target pose is in odom; compare against the true person
                # transformed into the same (possibly drifted) odom frame.
                delta_yaw = wrap(ryaw - yaw)
                c, sn = math.cos(-delta_yaw), math.sin(-delta_yaw)
                pdx, pdy = px - rx, py - ry
                true_person_odom = (
                    p.x + c * pdx - sn * pdy,
                    p.y + sn * pdx + c * pdy,
                    wrap(pyaw - delta_yaw),
                )
                provider_target_error = math.hypot(
                    provider_target[0] - true_person_odom[0],
                    provider_target[1] - true_person_odom[1],
                )
                provider_yaw_error = wrap(
                    provider_target[2] - true_person_odom[2]
                )
            if self.uwb_tag is not None:
                up = self.uwb_tag.point
                tag_wx = px + 0.20 * math.sin(pyaw)
                tag_wy = py - 0.20 * math.cos(pyaw)
                # Convert measured base_link tag and true tag into base.
                bx, by = world_to_base(
                    tag_wx, tag_wy, rx, ry, ryaw
                )
                uwb_tag_error = math.hypot(up.x - bx, up.y - by)
            if person_clearance < self.person_clearance_min:
                self.person_clearance_min = person_clearance
                self.person_clearance_sample = {
                    't': self.clock_s,
                    'robot_x': rx,
                    'robot_y': ry,
                    'robot_yaw': ryaw,
                    'person_x': px,
                    'person_y': py,
                    'person_yaw': pyaw,
                    'target_base_x': rel_x,
                    'target_base_y': rel_y,
                    'target_distance_m': tdist,
                    'person_clearance_m': person_clearance,
                }
        self.samples.append({
            't': self.clock_s,
            'x': p.x, 'y': p.y, 'yaw': yaw,
            'v': speed, 'wz': msg.twist.twist.angular.z,
            'true_robot': true_robot,
            'true_person': true_person,
            'true_target_base_x': rel_x,
            'true_target_base_y': rel_y,
            'odom_drift_m': odom_drift_m,
            'odom_yaw_drift_rad': odom_yaw_drift,
            'state': self.state,
            'risk': self.risk_mode,
            'speed_limit': self.speed_limit,
            'target_distance_m': tdist,
            'person_clearance_m': person_clearance,
            'heel_error_m': heel_error,
            'yaw_error_rad': yaw_error,
            'provider_target': provider_target,
            'provider_target_error_m': provider_target_error,
            'provider_yaw_error_rad': provider_yaw_error,
            'provider_target_source': self.target_source,
            'provider_target_velocity': self.target_velocity,
            'uwb_tag_error_m': uwb_tag_error,
        })

    def _scan(self, msg):
        self.scan_count += 1

    def _cliff(self, msg):
        self.cliff_count += 1

    def _target(self, msg):
        self.target_count += 1
        self.target = msg

    def _target_source(self, msg):
        self.target_source_count += 1
        self.target_source = msg.data.strip().lower()

    def _target_velocity(self, msg):
        self.target_velocity = [
            float(msg.twist.linear.x), float(msg.twist.linear.y)
        ]

    def _uwb_tag(self, msg):
        self.uwb_tag_count += 1
        self.uwb_tag = msg

    def _uwb_diag(self, msg):
        for status in msg.status:
            reason = str(status.message).strip() or 'empty'
            self.uwb_diag_counts[reason] = (
                self.uwb_diag_counts.get(reason, 0) + 1
            )

    def _uwb_ranges(self, msg):
        self.uwb_range_count += 1
        record = {
            't': float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
            'ranges': [float(v) if math.isfinite(float(v)) else None
                       for v in msg.ranges_m],
        }
        if self.gazebo_poses is not None:
            snap = self.gazebo_poses.snapshot()
            if snap is not None:
                tr, tp = snap
                rx, ry, ryaw = tr
                px, py, pyaw = tp
                tag_wx = px + 0.20 * math.sin(pyaw)
                tag_wy = py - 0.20 * math.cos(pyaw)
                bx, by = world_to_base(tag_wx, tag_wy, rx, ry, ryaw)
                record['true_tag_base'] = [bx, by]
                record['true_robot'] = list(tr)
                record['true_person'] = list(tp)
        self.uwb_blocks.append(record)

    def _heel(self, msg):
        self.heel_count += 1
        self.heel = msg

    def _state(self, msg):
        self.state_count += 1
        self.state = msg.data.strip().upper()
        if self.state:
            self.states_seen.add(self.state)

    def _risk(self, msg):
        self.risk_count += 1
        self.risk_mode = msg.data.strip().upper()
        if self.risk_mode:
            self.risk_seen.add(self.risk_mode)

    def _speed(self, msg):
        self.speed_limit = float(msg.data)

    def _cmd(self, topic, msg):
        self.cmd_counts[topic] += 1
        linear = float(msg.twist.linear.x)
        angular = float(msg.twist.angular.z)
        v = abs(linear)
        if v > 0.005:
            self.cmd_nonzero[topic] += 1
        if v > self.max_cmd_linear[topic]:
            self.max_cmd_linear[topic] = v
        if abs(angular) > 0.005:
            self.cmd_nonzero_angular[topic] += 1

    def sim_time(self):
        return self.clock_s


def spin_sim(node, seconds, proc=None, wall_limit=120.0):
    start = node.sim_time()
    deadline = time.monotonic() + wall_limit
    while node.sim_time() is None or node.sim_time() - start < seconds:
        if proc is not None and proc.poll() is not None:
            raise RuntimeError('process exited early')
        if time.monotonic() > deadline:
            raise RuntimeError(f'simulation clock stalled for {seconds:.1f}s')
        rclpy.spin_once(node, timeout_sec=0.05)


def wait_lifecycle_active(node, name, timeout):
    client = node.create_client(GetState, f'/{name}/get_state')
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        response = call_service(node, client, GetState.Request(), 1.0)
        if response is not None and response.current_state.id == 3:
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return False


def run(args):
    outdir = Path(args.outdir).resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    turn_case = str(args.turn_case or '').strip().lower()
    if turn_case not in (
        '', 'stationary_left', 'stationary_right',
        'follow_left', 'follow_right',
    ):
        raise ValueError(f'unknown turn case: {args.turn_case!r}')
    runtime_route_name = args.route_name
    if turn_case == 'follow_left':
        runtime_route_name = 'turn_left_standing'
    elif turn_case == 'follow_right':
        runtime_route_name = 'turn_right_standing'
    sc = Scenario(
        # Open-room follow world; keep the doorway wall clear of the full
        # smoothed follow route and its right-hand heel offset.
        door_x=18.0, door_width=1.2, door_offset=0.0,
        approach_angle_deg=0.0, corridor_width=24.0,
        corridor_start_x=-2.0, wall_half_span=16.0, goal_depth=1.0,
        follow_person=True,
        # Stationary in-place pivot happens at the spawn origin, clear of the
        # physical person obstacle; follow cases keep the default person pose.
        follow_person_x=(
            2.5 if str(args.turn_case or '').strip().lower().startswith(
                'stationary'
            ) else 0.60
        ),
        follow_person_y=(
            2.0 if str(args.turn_case or '').strip().lower().startswith(
                'stationary'
            ) else 0.55
        ),
    )
    world_path = outdir / 'world.sdf'
    write_world(world_path, sc)

    env = evaluation_env()
    # gz.transport reads the partition when its Node is created, so join the
    # same partition as the simulator subprocess to receive pose/info.
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']
    sim_log = outdir / 'sim.log'
    runtime_log = outdir / 'runtime.log'
    result_path = outdir / 'result.json'
    result = {'outcome': 'not_started', 'success': False, 'detail': '',
              'world': str(world_path), 'log_files': {
                  'sim': str(sim_log), 'runtime': str(runtime_log)}}
    rclpy.init()
    node = FollowEvalNode()
    sim_proc = runtime_proc = None
    sim_handle = runtime_handle = None
    try:
        sim_cmd = display_prefix(env) + [
            'ros2', 'launch', 'k9_robot_bringup', 'k9_robot_gazebo.launch.py',
            f'world:={world_path}', 'gui:=false', 'rviz:=false',
            'cmd_vel_topic:=/diff_drive_controller/cmd_vel',
            f'self_return_range_m:={args.self_return_range_m}',
        ]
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
        spin_sim(node, 0.5, proc=sim_proc, wall_limit=30.0)
        if node.gazebo_poses.snapshot() is None:
            if not spin_until(
                node,
                lambda: node.gazebo_poses.snapshot() is not None,
                10.0,
                proc=sim_proc,
            ):
                raise RuntimeError(
                    'true Gazebo robot/person poses not available'
                )

        runtime_cmd = [
            'ros2', 'launch', 'k9_nav_tuning',
            'follow_ground_truth.launch.py',
            f'self_return_range_m:={args.self_return_range_m}',
            f'route_name:={runtime_route_name}',
            (
                'follow_person:=false'
                if turn_case in ('stationary_left', 'stationary_right')
                else 'follow_person:=true'
            ),
        ]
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
        stationary_turn = turn_case in (
            'stationary_left', 'stationary_right'
        )
        follow_turn = turn_case in ('follow_left', 'follow_right')
        initial_true_robot = None
        turn_command = None
        expected_turn_yaw = 0.0
        if turn_case:
            is_left = turn_case.endswith('left')
            turn_command = 'TURN_LEFT' if is_left else 'TURN_RIGHT'
            expected_turn_yaw = (
                math.pi / 2.0 if is_left else -math.pi / 2.0
            )

        route_duration = route_for_name(
            runtime_route_name
        ).keyframes[-1].t_s
        if stationary_turn:
            t_start = node.sim_time()
            snap = node.gazebo_poses.snapshot() if node.gazebo_poses else None
            if snap is not None:
                initial_true_robot = [float(v) for v in snap[0]]
            request_pub.publish(String(data=turn_command))
            pivot_state = (
                'TURN_LEFT_PIVOT' if expected_turn_yaw > 0
                else 'TURN_RIGHT_PIVOT'
            )
            if not spin_until(
                node,
                lambda: pivot_state in node.states_seen,
                12.0,
                proc=runtime_proc,
            ):
                raise RuntimeError(
                    f'never entered {pivot_state}; states={sorted(node.states_seen)}'
                )
            if not spin_until(
                node,
                lambda: node.state and not node.state.startswith('TURN_'),
                25.0,
                proc=runtime_proc,
            ):
                raise RuntimeError(
                    f'pivot did not finish; state={node.state}'
                )
            spin_sim(node, 0.5, proc=runtime_proc, wall_limit=20.0)
        else:
            request_pub.publish(String(data='FOLLOW_ME'))
            spin_sim(node, 0.2, proc=runtime_proc, wall_limit=20.0)
            start_pub.publish(Bool(data=True))
            t_start = node.sim_time()
            if follow_turn:
                if not spin_until(
                    node,
                    lambda: node.state in ('HEEL_HOLD', 'FOLLOW'),
                    10.0,
                    proc=runtime_proc,
                ):
                    raise RuntimeError(
                        f'did not reach heel before turn; state={node.state}'
                    )
                # Send the turn command shortly before the target's in-place
                # yaw rotation starts at t=6.0 s on the turn route.
                wait_s = (t_start + 5.5) - node.sim_time()
                if wait_s > 0.0:
                    spin_sim(
                        node, wait_s, proc=runtime_proc,
                        wall_limit=args.wall_timeout,
                    )
                request_pub.publish(String(data=turn_command))
                arc_state = (
                    'TURN_LEFT_ARC' if expected_turn_yaw > 0
                    else 'TURN_RIGHT_ARC'
                )
                if not spin_until(
                    node,
                    lambda: arc_state in node.states_seen,
                    10.0,
                    proc=runtime_proc,
                ):
                    raise RuntimeError(
                        f'never entered {arc_state}; '
                        f'states={sorted(node.states_seen)}'
                    )
            end_time = t_start + route_duration + 2.0
            if follow_turn:
                end_time = max(end_time, node.sim_time() + 8.0)
            remaining_s = end_time - node.sim_time()
            if remaining_s > 0.0:
                spin_sim(
                    node, remaining_s, proc=runtime_proc,
                    wall_limit=args.wall_timeout,
                )
            settle_deadline = time.monotonic() + 15.0
            while time.monotonic() < settle_deadline:
                latest = node.samples[-1] if node.samples else None
                if (
                    latest is not None
                    and latest.get('heel_error_m') is not None
                    and node.clock_s is not None
                    and node.clock_s - latest['t'] < 0.5
                ):
                    he = latest['heel_error_m']
                    ye = latest['yaw_error_rad']
                    v = abs(float(latest['v']))
                    wz = abs(float(latest['wz']))
                    if (
                        he < 0.20 and abs(ye) < 0.12
                        and v < 0.02 and wz < 0.03
                        and not node.state.startswith('TURN_')
                    ):
                        break
                spin_sim(node, 0.1, proc=runtime_proc, wall_limit=20.0)

        # Summarise the initial-to-final ground-truth comparison.
        start_sample = min(node.samples, key=lambda s: abs(s['t'] - t_start))
        route_samples = [s for s in node.samples if s['t'] >= t_start]
        follow_samples = [s for s in route_samples if s['state'] == 'FOLLOW']
        final_sample = next(
            (s for s in reversed(route_samples)
             if s.get('heel_error_m') is not None),
            None,
        )
        final_error = (
            None if final_sample is None else final_sample['heel_error_m']
        )
        final_yaw_error = (
            None if final_sample is None else final_sample['yaw_error_rad']
        )
        if node.odom is not None:
            op = node.odom.pose.pose.position
            oq = node.odom.pose.pose.orientation
            odom_pose = [float(op.x), float(op.y),
                         float(yaw_from_quaternion(oq))]
        else:
            odom_pose = None
        final_snapshot = (
            None if node.gazebo_poses is None
            else node.gazebo_poses.snapshot()
        )
        if final_snapshot is not None:
            final_true_robot = [float(v) for v in final_snapshot[0]]
            final_true_person = [float(v) for v in final_snapshot[1]]
        else:
            final_true_robot = final_true_person = None
        if node.target is not None:
            tp = node.target.pose.position
            target_pose = [float(tp.x), float(tp.y),
                           float(yaw_from_quaternion(
                               node.target.pose.orientation))]
        else:
            target_pose = None

        # Recompute heel error for every sample from the state and final heel
        # goal isn't meaningful while moving, so report tracking and final.
        max_v = max((abs(s['v']) for s in route_samples), default=0.0)
        min_target_sample = min(
            (s for s in route_samples
             if s['target_distance_m'] is not None),
            key=lambda s: s['target_distance_m'],
            default=None,
        )
        min_target_distance = (
            None if min_target_sample is None
            else min_target_sample['target_distance_m']
        )
        heel_errors = [
            s['heel_error_m'] for s in route_samples
            if s.get('heel_error_m') is not None
            and s['state'] in ('FOLLOW', 'HEEL_HOLD')
        ]
        provider_errors = [
            s['provider_target_error_m'] for s in route_samples
            if s.get('provider_target_error_m') is not None
        ]
        provider_error_rms = (
            math.sqrt(sum(v * v for v in provider_errors)
                      / len(provider_errors))
            if provider_errors else None
        )
        provider_error_max = max(provider_errors, default=None)
        provider_sources = sorted({
            s.get('provider_target_source', '')
            for s in route_samples if s.get('provider_target_source')
        })
        heel_error_mean = (
            sum(heel_errors) / len(heel_errors) if heel_errors else None
        )
        heel_error_rms = (
            math.sqrt(sum(v * v for v in heel_errors) / len(heel_errors))
            if heel_errors else None
        )
        person_clearance_min = (
            node.person_clearance_min
            if math.isfinite(node.person_clearance_min) else None
        )
        person_collision = (
            person_clearance_min is not None and person_clearance_min < -0.01
        )
        spin_chain_ok = (
            all(count > 0 for count in node.cmd_counts.values())
            and all(
                node.cmd_nonzero_angular[key] > 0
                for key in (
                    '/k9/mux/cmd_vel',
                    '/k9/collision/cmd_vel',
                    '/diff_drive_controller/cmd_vel',
                )
            )
        )
        chain_ok = (
            spin_chain_ok if stationary_turn
            else all(count > 0 for count in node.cmd_nonzero.values())
        )
        max_cmd = node.max_cmd_linear
        final_settled = (
            final_error is not None and final_error <= args.heel_tolerance_m
            and abs(final_yaw_error) <= args.yaw_tolerance_rad
        )
        pivot_state = (
            'TURN_LEFT_PIVOT' if expected_turn_yaw > 0
            else 'TURN_RIGHT_PIVOT'
        )
        arc_state = (
            'TURN_LEFT_ARC' if expected_turn_yaw > 0
            else 'TURN_RIGHT_ARC'
        )
        turn_yaw_delta = None
        turn_position_drift = None
        turn_yaw_error = None
        target_turn_yaw_error = None
        if stationary_turn:
            if initial_true_robot is not None and final_true_robot is not None:
                turn_yaw_delta = wrap(
                    final_true_robot[2] - initial_true_robot[2]
                )
                turn_position_drift = math.hypot(
                    final_true_robot[0] - initial_true_robot[0],
                    final_true_robot[1] - initial_true_robot[1],
                )
                turn_yaw_error = wrap(turn_yaw_delta - expected_turn_yaw)
            success = bool(
                initial_true_robot is not None
                and final_true_robot is not None
                and pivot_state in node.states_seen
                and spin_chain_ok
                and turn_yaw_error is not None
                and abs(turn_yaw_error) <= 0.12
                and turn_position_drift is not None
                and turn_position_drift <= 0.12
                and not person_collision
            )
            detail = (
                f'turn={pivot_state} yaw_delta={turn_yaw_delta:.3f}rad '
                f'yaw_error={turn_yaw_error:.3f}rad '
                f'position_drift={turn_position_drift:.3f}m '
                f'spin_chain={spin_chain_ok}'
                if turn_yaw_delta is not None
                and turn_yaw_error is not None
                and turn_position_drift is not None
                else 'missing stationary turn poses'
            )
        elif follow_turn:
            final_target_yaw = None
            if final_true_person is not None:
                final_target_yaw = final_true_person[2]
            elif target_pose is not None:
                final_target_yaw = target_pose[2]
            if final_target_yaw is not None:
                target_turn_yaw_error = wrap(
                    final_target_yaw - expected_turn_yaw
                )
            success = bool(
                target_pose is not None
                and node.true_pose_samples > 0
                and arc_state in node.states_seen
                and final_settled
                and chain_ok
                and 'OPEN' in node.risk_seen
                and max_v >= 0.15
                and target_turn_yaw_error is not None
                and abs(target_turn_yaw_error) <= 0.08
                and not person_collision
            )
            detail = (
                f'turn={arc_state} final_heel_error={final_error:.3f}m '
                f'final_yaw_error={final_yaw_error:.3f}rad '
                f'target_yaw_error={target_turn_yaw_error:.3f}rad '
                f'max_v={max_v:.3f}m/s open={("OPEN" in node.risk_seen)} '
                f'chain={chain_ok} '
                f'person_clr={person_clearance_min if person_clearance_min is None else round(person_clearance_min, 3)}m'
                if final_error is not None
                and final_yaw_error is not None
                and target_turn_yaw_error is not None
                else 'missing follow turn pose or heel goal'
            )
        else:
            success = bool(
                target_pose is not None
                and node.true_pose_samples > 0
                and node.states_seen
                and final_settled
                and chain_ok
                and 'OPEN' in node.risk_seen
                and max_v >= args.min_peak_speed_mps
                and not person_collision
            )
            detail = (
                f'final_heel_error={final_error:.3f}m '
                f'final_yaw_error={final_yaw_error:.3f}rad '
                f'max_v={max_v:.3f}m/s open={("OPEN" in node.risk_seen)} '
                f'chain={chain_ok} person_clr={person_clearance_min if person_clearance_min is None else round(person_clearance_min, 3)}m'
                if final_error is not None and final_yaw_error is not None
                else 'missing final pose or heel goal'
            )
        result.update({
            'outcome': 'success' if success else 'failed',
            'success': success,
            'detail': detail,
            'turn_case': turn_case,
            'expected_turn_yaw_rad': (
                expected_turn_yaw if turn_case else None
            ),
            'turn_yaw_delta_rad': turn_yaw_delta,
            'turn_position_drift_m': turn_position_drift,
            'turn_yaw_error_rad': turn_yaw_error,
            'target_turn_yaw_error_rad': target_turn_yaw_error,
            'initial_true_robot_pose': initial_true_robot,
            'spin_chain_ok': spin_chain_ok,
            'runtime_end_sim_s': node.sim_time(),
            'route_duration_s': route_duration,
            'samples': len(node.samples),
            'target_count': node.target_count,
            'heel_count': node.heel_count,
            'scan_count': node.scan_count,
            'states_seen': sorted(node.states_seen),
            'risk_modes_seen': sorted(node.risk_seen),
            'max_speed_mps': max_v,
            'final_heel_error_m': final_error,
            'final_yaw_error_rad': final_yaw_error,
            'final_odom_pose': odom_pose,
            'final_true_robot_pose': final_true_robot,
            'final_true_person_pose': final_true_person,
            'final_target_pose': target_pose,
            'final_heel_goal': None if node.heel is None else [
                float(node.heel.pose.position.x),
                float(node.heel.pose.position.y),
            ],
            'true_pose_samples': node.true_pose_samples,
            'odom_drift_min_m': (
                node.odom_drift_min_m
                if math.isfinite(node.odom_drift_min_m) else None
            ),
            'odom_drift_max_m': node.odom_drift_max_m,
            'odom_yaw_drift_max_rad': node.odom_yaw_drift_max_rad,
            'min_target_distance_m': min_target_distance,
            'min_target_distance_sample': min_target_sample,
            'person_radius_m': PERSON_RADIUS_M,
            'min_person_clearance_m': person_clearance_min,
            'min_person_clearance_sample': node.person_clearance_sample,
            'person_collision': person_collision,
            'heel_error_mean_m': heel_error_mean,
            'heel_error_rms_m': heel_error_rms,
            'heel_error_max_m': max(heel_errors, default=None),
            'provider_target_error_rms_m': provider_error_rms,
            'provider_target_error_max_m': provider_error_max,
            'provider_target_sources': provider_sources,
            'uwb_tag_count': node.uwb_tag_count,
            'uwb_range_count': node.uwb_range_count,
            'uwb_diag_counts': dict(sorted(node.uwb_diag_counts.items())),
            'cmd_counts': node.cmd_counts,
            'cmd_nonzero': node.cmd_nonzero,
            'cmd_nonzero_angular': node.cmd_nonzero_angular,
            'max_cmd_linear_mps': max_cmd,
            'chain_ok': chain_ok,
            'start_sample': start_sample,
            'follow_samples': len(follow_samples),
            'samples_tail': route_samples[-10:],
        })
    except Exception as exc:
        result['outcome'] = 'error'
        result['detail'] = f'{type(exc).__name__}: {exc}'
        result['traceback'] = traceback.format_exc()
    finally:
        stop_processes([runtime_proc, sim_proc])
        for handle in (sim_handle, runtime_handle):
            if handle is not None:
                handle.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n')
        if node.samples:
            (outdir / 'samples.json').write_text(
                json.dumps(node.samples, separators=(',', ':'))
            )
        if node.uwb_blocks:
            (outdir / 'uwb_blocks.json').write_text(
                json.dumps(node.uwb_blocks, separators=(',', ':'))
            )
        print(json.dumps({k: result[k] for k in (
            'outcome', 'success', 'detail', 'max_speed_mps',
            'final_heel_error_m', 'final_yaw_error_rad',
            'heel_error_rms_m', 'min_target_distance_m',
            'min_person_clearance_m', 'person_collision',
            'risk_modes_seen', 'states_seen', 'chain_ok',
        ) if k in result}, indent=2))
    return 0 if result.get('success') else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--outdir', default='/out/follow_gt')
    parser.add_argument('--sim-ready-timeout', type=float, default=240.0)
    parser.add_argument('--runtime-ready-timeout', type=float, default=60.0)
    parser.add_argument('--wall-timeout', type=float, default=180.0)
    parser.add_argument('--heel-tolerance-m', type=float, default=0.30)
    parser.add_argument('--yaw-tolerance-rad', type=float, default=0.35)
    parser.add_argument('--min-peak-speed-mps', type=float, default=1.0)
    parser.add_argument('--self-return-range-m', type=float, default=0.35,
                        help='LD06 self-return cutoff passed to sim/follow nodes')
    parser.add_argument('--route-name', default='open_room',
                        help='Follow route: open_room or hard_corners')
    parser.add_argument('--turn-case', default='',
                        help=(
                            'Optional voice-turn case: stationary_left, '
                            'stationary_right, follow_left or follow_right'
                        ))
    args = parser.parse_args(argv)
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
