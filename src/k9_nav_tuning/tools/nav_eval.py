#!/usr/bin/env python3
"""Run one headless K9 doorway evaluation and write result.json.

The evaluator starts the existing Gazebo bring-up, waits for clock/odometry,
starts the existing k9_ros2_nav navigation launch (with an optional parameter
overlay), sends one NavigateToPose goal through the generated doorway, records
clearance/collision/success metrics, and shuts both launches down.

It is meant to run on ROS 2 Jazzy or Lyrical inside the k9_nav_tuning Docker
image, or on any sourced workspace with Gazebo, Nav2 and xvfb-run available.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
import traceback
import uuid
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8MultiArray
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool

sys.path.insert(0, str(Path(__file__).resolve().parent))
from doorway_world import (  # noqa: E402
    _add_scenario_args,
    scenario_from_namespace,
    scenario_metadata,
    write_world,
)
from nav_geometry import (  # noqa: E402
    footprint_polygon,
    min_box_clearance,
    path_min_clearance,
)
from nav_overlay import build_overlay, load_yaml, write_yaml  # noqa: E402

ROBOT_DOMAIN_ID = '9'
DEFAULT_DOMAIN_ID = '19'
NAV_NODES = (
    'planner_server',
    'controller_server',
    'behavior_server',
    'velocity_smoother',
    'bt_navigator',
)
CHAIN_TOPICS = (
    '/cmd_vel_nav',
    '/k9/mux/cmd_vel',
    '/k9/collision/cmd_vel',
    '/diff_drive_controller/cmd_vel',
)
LIFECYCLE_ACTIVE = 3
STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'unknown',
    GoalStatus.STATUS_ACCEPTED: 'accepted',
    GoalStatus.STATUS_EXECUTING: 'executing',
    GoalStatus.STATUS_CANCELING: 'canceling',
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_CANCELED: 'canceled',
    GoalStatus.STATUS_ABORTED: 'aborted',
}


class Aborted(Exception):
    def __init__(self, outcome: str, detail: str):
        super().__init__(detail)
        self.outcome = outcome
        self.detail = detail


class EvalNode(Node):
    def __init__(self):
        super().__init__(
            'k9_nav_eval',
            parameter_overrides=[
                Parameter(
                    'use_sim_time', Parameter.Type.BOOL, True
                )
            ],
        )
        self.clock_msg = None
        self.clock_count = 0
        self.odom = None
        self.odom_count = 0
        self.plan = None
        self.plan_count = 0
        self.scan_count = 0
        self.scan_forward_min = math.inf
        self.scan_forward_close_max = 0
        self.scan_forward_ranges = []
        self.cliff_count = 0
        self.cmd_counts = {topic: 0 for topic in CHAIN_TOPICS}
        self.cmd_nonzero = {topic: 0 for topic in CHAIN_TOPICS}
        self.max_cmd_linear = {topic: 0.0 for topic in CHAIN_TOPICS}
        self._subs = [
            self.create_subscription(
                Clock, '/clock', self._on_clock, qos_profile_sensor_data),
            self.create_subscription(
                Odometry, '/odom', self._on_odom, qos_profile_sensor_data),
            self.create_subscription(
                RosPath, '/plan', self._on_plan, qos_profile_sensor_data),
            self.create_subscription(
                LaserScan, '/scan', self._on_scan, qos_profile_sensor_data),
            self.create_subscription(
                UInt8MultiArray, '/k9/cliff/states', self._on_cliff, 10),
        ]
        for topic in CHAIN_TOPICS:
            self._subs.append(self.create_subscription(
                TwistStamped, topic,
                lambda msg, t=topic: self._on_cmd(t, msg), 10,
            ))

    def _on_clock(self, msg):
        self.clock_msg = msg
        self.clock_count += 1

    def _on_odom(self, msg):
        self.odom = msg
        self.odom_count += 1

    def _on_plan(self, msg):
        self.plan = msg
        self.plan_count += 1

    def _on_scan(self, msg):
        self.scan_count += 1
        close = 0
        forward = []
        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) > 0.6 or not math.isfinite(r):
                continue
            if r < self.scan_forward_min:
                self.scan_forward_min = r
            if r < 0.45:
                close += 1
            if len(forward) < 6 and abs(angle) < 0.15:
                forward.append([round(math.degrees(angle), 1), round(r, 3)])
        if close > self.scan_forward_close_max:
            self.scan_forward_close_max = close
        if forward:
            self.scan_forward_ranges = forward

    def _on_cliff(self, msg):
        self.cliff_count += 1

    def _on_cmd(self, topic, msg):
        self.cmd_counts[topic] += 1
        speed = abs(float(msg.twist.linear.x))
        angular = abs(float(msg.twist.angular.z))
        if speed > 0.005 or angular > 0.005:
            self.cmd_nonzero[topic] += 1
        if speed > self.max_cmd_linear[topic]:
            self.max_cmd_linear[topic] = speed

    def sim_time(self):
        if self.clock_msg is None:
            return None
        stamp = self.clock_msg.clock
        return stamp.sec + stamp.nanosec * 1e-9


def spin_until(node, predicate, wall_timeout, proc=None):
    deadline = time.monotonic() + wall_timeout
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            return False
        if predicate():
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return predicate()


def spin_future(node, future, timeout):
    deadline = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() >= deadline:
            return False
        rclpy.spin_once(node, timeout_sec=0.05)
    return True


def call_service(node, client, request, timeout):
    deadline = time.monotonic() + timeout
    while not client.service_is_ready():
        if time.monotonic() >= deadline:
            return None
        rclpy.spin_once(node, timeout_sec=0.05)
    try:
        future = client.call_async(request)
    except Exception:
        return None
    while not future.done():
        if time.monotonic() >= deadline:
            return None
        rclpy.spin_once(node, timeout_sec=0.05)
    try:
        return future.result()
    except Exception:
        return None


def wait_nav_active(node, names, wall_timeout, proc=None):
    clients = {
        name: node.create_client(GetState, f'/{name}/get_state')
        for name in names
    }
    labels = {name: 'unknown' for name in names}
    deadline = time.monotonic() + wall_timeout
    while time.monotonic() < deadline:
        if proc is not None and proc.poll() is not None:
            return False, labels
        remaining = max(0.2, deadline - time.monotonic())
        for name in names:
            response = call_service(
                node, clients[name], GetState.Request(), min(3.0, remaining)
            )
            if response is not None:
                labels[name] = (
                    f'{response.current_state.id}:{response.current_state.label}'
                )
        if all(label.startswith(f'{LIFECYCLE_ACTIVE}:')
               for label in labels.values()):
            return True, labels
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    return False, labels


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def pre_spin(node, degrees, proc=None, rate=1.30, timeout=90.0):
    """Use Logo's signed braking profile and verify the stop on fresh odometry.

    The target stays just below the drive controller angular limit (1.3837
    rad/s); profile_speed handles acceleration and braking smoothly.
    """
    from k9_move_test import profile_speed

    target = math.radians(degrees)
    tolerance = math.radians(1)
    if not math.isfinite(target) or not math.isfinite(rate) or rate <= 0:
        raise ValueError('Invalid pre-spin target or speed')
    pub = node.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
    def command(speed):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.angular.z = speed
        pub.publish(msg)

    deadline = time.monotonic() + timeout
    start_sim = node.sim_time()
    last_yaw = None
    sample = node.odom_count
    last_update = time.monotonic()
    settled_since = None
    turned = 0.0
    try:
        while time.monotonic() < deadline:
            if proc is not None and proc.poll() is not None:
                raise Aborted('pre_spin_failed', 'Navigation exited during pre-spin')
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.odom_count == sample:
                if time.monotonic() - last_update > 1.0:
                    raise Aborted('pre_spin_failed', 'No fresh wheel odometry')
                continue
            sample = node.odom_count
            last_update = time.monotonic()
            odom = node.odom
            yaw = quaternion_to_yaw(odom.pose.pose.orientation)
            velocity = odom.twist.twist
            if not all(math.isfinite(v) for v in (yaw, velocity.angular.z, velocity.linear.x)):
                raise Aborted('pre_spin_failed', 'Non-finite wheel odometry')
            if last_yaw is not None:
                turned += angle_diff(yaw, last_yaw)
            last_yaw = yaw
            error = target - turned
            command(profile_speed(error, velocity.angular.z, rate, brake_accel=1.2,
                                  gain=2.0, min_speed=min(rate, 0.02),
                                  tolerance=tolerance, reversal_threshold=0.015))
            if (abs(error) <= tolerance and abs(velocity.angular.z) <= 0.015
                    and abs(velocity.linear.x) <= 0.005):
                stamp = odom.header.stamp.sec + odom.header.stamp.nanosec * 1e-9
                if settled_since is None:
                    settled_since = stamp
                if stamp - settled_since >= 0.5:
                    break
            else:
                settled_since = None
        else:
            raise Aborted('pre_spin_failed', f'Pre-spin timed out at {math.degrees(turned):.1f} deg')
    finally:
        command(0.0)
        node.destroy_publisher(pub)
    end_sim = node.sim_time()
    return {
        'target_deg': degrees,
        'deg_turned': math.degrees(turned),
        'sim_s': (end_sim - start_sim)
        if end_sim is not None and start_sim is not None else None,
    }


def evaluation_env():
    env = os.environ.copy()
    domain = env.setdefault('ROS_DOMAIN_ID', DEFAULT_DOMAIN_ID)
    if str(domain) == ROBOT_DOMAIN_ID:
        raise RuntimeError(
            'Refusing to run on ROS_DOMAIN_ID=9 (the robot domain); use 19.'
        )
    env.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    env.pop('CYCLONEDDS_URI', None)
    env['GZ_PARTITION'] = f'k9_nav_eval_{os.getpid()}_{uuid.uuid4().hex[:6]}'
    env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    env.setdefault('MESA_LOADER_DRIVER_OVERRIDE', 'llvmpipe')
    env['PYTHONUNBUFFERED'] = '1'
    return env


def display_prefix(env):
    if env.get('DISPLAY') or not shutil.which('xvfb-run'):
        return []
    return ['xvfb-run', '-a', '-s', '-screen 0 1280x1024x24']


def start_launch(cmd, log_path, env):
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    handle = log_path.open('w')
    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )
    return proc, handle


def stop_processes(procs, grace=12.0):
    procs = [p for p in procs if p is not None]
    for proc in procs:
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
    deadline = time.monotonic() + grace
    for proc in procs:
        if proc.poll() is None:
            try:
                proc.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
    for proc in procs:
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except (ProcessLookupError, PermissionError):
                pass
    deadline = time.monotonic() + 5.0
    for proc in procs:
        if proc.poll() is None:
            try:
                proc.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    pass


def tail_lines(path, count=25):
    try:
        lines = Path(path).read_text(errors='replace').splitlines()
    except OSError:
        return []
    return lines[-count:]


def run_evaluation(args):
    outdir = Path(args.outdir).resolve()
    outdir.mkdir(parents=True, exist_ok=True)

    scenario = scenario_from_namespace(args)
    if args.world:
        if not args.scenario_json:
            raise ValueError('--world requires --scenario-json with wall metadata')
        world_path = Path(args.world).resolve()
        meta = json.loads(Path(args.scenario_json).read_text())
    else:
        world_path = outdir / 'world.sdf'
        meta = write_world(world_path, scenario)
    (outdir / 'scenario.json').write_text(
        json.dumps(meta, indent=2, sort_keys=True) + '\n'
    )

    base_overlay = load_yaml(args.overlay) if args.overlay else None
    overlay = build_overlay(args.set, base=base_overlay)
    overlay_path = write_yaml(outdir / 'overlay.yaml', overlay)

    env = evaluation_env()
    sim_log = outdir / 'sim.log'
    nav_log = outdir / 'nav.log'
    result_path = outdir / 'result.json'

    result = {
        'outcome': 'not_started',
        'success': False,
        'detail': '',
        'scenario': meta,
        'world': str(world_path),
        'overlay': overlay,
        'overlay_file': str(overlay_path),
        'log_files': {'sim': str(sim_log), 'nav': str(nav_log)},
        'environment': {
            'ROS_DOMAIN_ID': env.get('ROS_DOMAIN_ID'),
            'GZ_PARTITION': env.get('GZ_PARTITION'),
            'ROS_DISTRO': env.get('ROS_DISTRO', ''),
        },
    }

    rclpy.init()
    node = EvalNode()
    sim_proc = nav_proc = None
    safety_proc = cliff_proc = None
    sim_handle = nav_handle = safety_handle = cliff_handle = None
    goal_handle = None
    result_future = None
    goal_sent = False

    try:
        if not world_path.is_file():
            raise Aborted('scenario_failed', f'world not found: {world_path}')

        sim_cmd = display_prefix(env) + [
            'ros2', 'launch', 'k9_robot_bringup', 'k9_robot_gazebo.launch.py',
            f'world:={world_path}', 'gui:=false', 'rviz:=false',
        ]
        if args.command_path:
            sim_cmd.append('cmd_vel_topic:=/diff_drive_controller/cmd_vel')
        result['launches'] = {'sim': sim_cmd}
        sim_proc, sim_handle = start_launch(sim_cmd, sim_log, env)

        ready = spin_until(
            node,
            lambda: node.clock_count >= 3 and node.odom_count >= 3,
            args.sim_ready_timeout,
            proc=sim_proc,
        )
        if sim_proc.poll() is not None:
            raise Aborted(
                'sim_failed',
                f'simulation launch exited with code {sim_proc.returncode}',
            )
        if not ready:
            raise Aborted(
                'sim_failed',
                f'simulation not ready: clock={node.clock_count} '
                f'odom={node.odom_count}',
            )
        t_ready = node.sim_time()
        advancing = spin_until(
            node,
            lambda: node.sim_time() is not None and t_ready is not None
            and node.sim_time() > t_ready + 0.5,
            30.0,
            proc=sim_proc,
        )
        if not advancing:
            raise Aborted('sim_failed', 'simulation clock is not advancing')

        if args.command_path:
            safety_log = outdir / 'safety.log'
            cliff_log = outdir / 'cliff.log'
            result['log_files'].update({
                'safety': str(safety_log), 'cliff': str(cliff_log),
            })
            nav_share = Path(get_package_share_directory('k9_ros2_nav'))
            safety_cmd = [
                'ros2', 'launch', 'k9_ros2_nav', 'command_path.launch.py',
                'use_sim_time:=true',
                'collision_config:='
                + str(nav_share / 'config' / 'drive_collision_sim.yaml'),
                'collision_scan_input_topic:=/k9/sim/safety_scan',
                'collision_scan_output_topic:=/k9/safety_scan',
                'gate_startup_timeout_s:=10.0',
            ]
            cliff_cmd = [
                'ros2', 'run', 'k9_nav_tuning', 'sim_safety_inputs.py',
                '--ros-args', '-p', 'use_sim_time:=true',
            ]
            result['launches']['safety'] = safety_cmd
            result['launches']['cliff'] = cliff_cmd
            # Drive safety gate latches if no cliff vector arrives within its
            # startup window, so establish the simulated cliff stream first.
            cliff_proc, cliff_handle = start_launch(
                cliff_cmd, cliff_log, env)
            if not spin_until(
                node,
                lambda: node.cliff_count >= 3,
                30.0,
                proc=cliff_proc,
            ):
                raise Aborted(
                    'safety_failed',
                    'sim cliff states did not start publishing',
                )
            safety_proc, safety_handle = start_launch(
                safety_cmd, safety_log, env)
            active_safety, safety_states = wait_nav_active(
                node, ('collision_monitor',), 60.0, proc=safety_proc)
            result['collision_monitor_state'] = safety_states
            if not active_safety:
                raise Aborted(
                    'safety_failed',
                    f'Collision Monitor did not become active: {safety_states}',
                )
            if cliff_proc.poll() is not None:
                raise Aborted(
                    'safety_failed',
                    f'sim_safety_inputs exited with code {cliff_proc.returncode}',
                )
            watch_client = node.create_client(
                SetBool, '/k9/mux/watch_mode')
            response = call_service(
                node, watch_client, SetBool.Request(data=False), 15.0)
            if response is None or not response.success:
                raise Aborted(
                    'safety_failed', 'failed to hand over watch_mode to navigation')
            result['watch_mode_released'] = True

        nav_cmd = [
            'ros2', 'launch', 'k9_ros2_nav', 'navigation.launch.py',
            'use_sim_time:=true', f'params_file:={overlay_path}',
        ]
        result['launches']['nav'] = nav_cmd
        nav_proc, nav_handle = start_launch(nav_cmd, nav_log, env)

        active, states = wait_nav_active(
            node, NAV_NODES, args.nav_ready_timeout, proc=nav_proc
        )
        result['lifecycle_states'] = states
        if nav_proc.poll() is not None:
            raise Aborted(
                'nav_failed',
                f'navigation launch exited with code {nav_proc.returncode}',
            )
        if not active:
            raise Aborted(
                'nav_failed',
                f'Nav2 lifecycle nodes not active: {states}',
            )

        nav_client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        if not spin_until(node, nav_client.server_is_ready, 60.0,
                          proc=nav_proc):
            raise Aborted('nav_failed', 'navigate_to_pose action server missing')

        if args.pre_spin_deg:
            prespin = pre_spin(node, args.pre_spin_deg, proc=nav_proc)
            result['pre_spin'] = prespin
            result['pre_spin_deg_turned'] = round(prespin['deg_turned'], 1)

        goal_pose = meta['goal']
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'odom'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(goal_pose['x'])
        goal.pose.pose.position.y = float(goal_pose['y'])
        goal.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(float(goal_pose['yaw']))
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        result['goal'] = dict(goal_pose)

        send_future = nav_client.send_goal_async(goal)
        if not spin_future(node, send_future, 30.0):
            raise Aborted('goal_failed', 'timed out sending NavigateToPose goal')
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise Aborted('rejected', 'NavigateToPose goal was rejected')
        goal_sent = True
        result_future = goal_handle.get_result_async()

        start_wall = time.monotonic()
        start_sim = node.sim_time() or 0.0
        result['goal_sent_sim_s'] = round(start_sim, 3)

        boxes = meta['boxes']
        half_length = float(meta['footprint']['half_length'])
        half_width = float(meta['footprint']['half_width'])
        min_clearance = math.inf
        min_clearance_box = None
        collision_time = None
        plan_clearance = math.inf
        plan_clearance_box = None
        plan_footprint_clearance = math.inf
        plan_footprint_box = None
        last_plan = None
        plans = []
        processed_odom = -1
        processed_plan = -1
        trajectory = []
        last_sample_sim = -math.inf
        timeout_outcome = None
        final_pose = None

        while not result_future.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            for proc, outcome, label in (
                (sim_proc, 'sim_failed', 'simulation'),
                (nav_proc, 'nav_failed', 'navigation'),
                (safety_proc, 'safety_failed', 'command path'),
                (cliff_proc, 'safety_failed', 'sim safety inputs'),
            ):
                if proc is not None and proc.poll() is not None:
                    raise Aborted(
                        outcome,
                        f'{label} launch exited with code {proc.returncode}',
                    )

            sim_now = node.sim_time()
            if node.odom is not None and node.odom_count != processed_odom:
                processed_odom = node.odom_count
                pose = node.odom.pose.pose
                yaw = quaternion_to_yaw(pose.orientation)
                final_pose = {
                    'x': pose.position.x,
                    'y': pose.position.y,
                    'yaw': yaw,
                }
                poly = footprint_polygon(
                    pose.position.x, pose.position.y, yaw,
                    half_length, half_width,
                )
                clearance, box_name = min_box_clearance(poly, boxes)
                if clearance < min_clearance:
                    min_clearance, min_clearance_box = clearance, box_name
                if clearance < -0.01 and collision_time is None:
                    collision_time = sim_now
                if (sim_now is not None and sim_now - start_sim >= 0.0
                        and sim_now - last_sample_sim >= 0.25):
                    last_sample_sim = sim_now
                    trajectory.append([
                        round(sim_now - start_sim, 3),
                        round(pose.position.x, 4),
                        round(pose.position.y, 4),
                        round(yaw, 4),
                        round(clearance, 4),
                    ])

            if node.plan is not None and node.plan_count != processed_plan:
                processed_plan = node.plan_count
                points = [
                    (p.pose.position.x, p.pose.position.y)
                    for p in node.plan.poses
                ]
                if points:
                    clearance, box_name = path_min_clearance(points, boxes)
                    if clearance < plan_clearance:
                        plan_clearance, plan_clearance_box = clearance, box_name
                poses = []
                this_fp_clearance = math.inf
                this_fp_box = None
                path_length = 0.0
                prev_xy = None
                for p in node.plan.poses:
                    pyaw = quaternion_to_yaw(p.pose.orientation)
                    xy = (p.pose.position.x, p.pose.position.y)
                    if prev_xy is not None:
                        path_length += math.hypot(
                            xy[0] - prev_xy[0], xy[1] - prev_xy[1])
                    prev_xy = xy
                    poses.append([
                        round(p.pose.position.x, 4),
                        round(p.pose.position.y, 4),
                        round(pyaw, 4),
                    ])
                    poly = footprint_polygon(
                        p.pose.position.x, p.pose.position.y, pyaw,
                        half_length, half_width,
                    )
                    fp_clearance, fp_box = min_box_clearance(poly, boxes)
                    if fp_clearance < this_fp_clearance:
                        this_fp_clearance, this_fp_box = fp_clearance, fp_box
                    if fp_clearance < plan_footprint_clearance:
                        plan_footprint_clearance = fp_clearance
                        plan_footprint_box = fp_box
                plans.append({
                    'stamp_sim_s': node.plan.header.stamp.sec
                    + node.plan.header.stamp.nanosec * 1e-9,
                    'poses': len(poses),
                    'start': poses[0] if poses else None,
                    'end': poses[-1] if poses else None,
                    'path_length_m': round(path_length, 3),
                    'min_x': round(min(x for x, _, _ in poses), 3)
                    if poses else None,
                    'max_x': round(max(x for x, _, _ in poses), 3)
                    if poses else None,
                    'min_y': round(min(y for _, y, _ in poses), 3)
                    if poses else None,
                    'max_y': round(max(y for _, y, _ in poses), 3)
                    if poses else None,
                    'footprint_clearance_m': round(this_fp_clearance, 4)
                    if math.isfinite(this_fp_clearance) else None,
                    'footprint_clearance_box': this_fp_box,
                })
                last_plan = {
                    'stamp_sim_s': node.plan.header.stamp.sec
                    + node.plan.header.stamp.nanosec * 1e-9,
                    'frame_id': node.plan.header.frame_id,
                    'poses': poses,
                }

            if sim_now is not None and sim_now - start_sim > args.sim_timeout:
                timeout_outcome = 'timeout'
                break
            if time.monotonic() - start_wall > args.wall_timeout:
                timeout_outcome = 'wall_timeout'
                break

        status = None
        if timeout_outcome is not None:
            try:
                cancel_future = goal_handle.cancel_goal_async()
                spin_future(node, cancel_future, 5.0)
            except Exception:
                pass
            deadline = time.monotonic() + 5.0
            while not result_future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
        if result_future.done():
            try:
                status = result_future.result().status
            except Exception:
                status = None

        end_sim = node.sim_time() or start_sim
        sim_elapsed = end_sim - start_sim
        wall_elapsed = time.monotonic() - start_wall
        result['elapsed_sim_s'] = round(sim_elapsed, 3)
        result['elapsed_wall_s'] = round(wall_elapsed, 3)
        result['goal_status'] = (
            STATUS_NAMES.get(status, f'unknown:{status}')
            if status is not None else 'no_result'
        )

        if final_pose is not None:
            goal_error = math.hypot(
                final_pose['x'] - float(goal_pose['x']),
                final_pose['y'] - float(goal_pose['y']),
            )
            yaw_error = abs(angle_diff(
                final_pose['yaw'], float(goal_pose['yaw'])
            ))
        else:
            goal_error = math.inf
            yaw_error = math.inf
        result['final_pose'] = final_pose
        result['goal_error_m'] = (
            round(goal_error, 4) if math.isfinite(goal_error) else None
        )
        result['goal_yaw_error_rad'] = (
            round(yaw_error, 4) if math.isfinite(yaw_error) else None
        )

        collision = min_clearance < -0.01
        result['min_clearance_m'] = (
            round(min_clearance, 4) if math.isfinite(min_clearance) else None
        )
        result['min_clearance_box'] = min_clearance_box
        result['collision'] = collision
        result['collision_time_sim_s'] = (
            round(collision_time, 3) if collision_time is not None else None
        )
        result['plan_min_clearance_m'] = (
            round(plan_clearance, 4)
            if math.isfinite(plan_clearance) else None
        )
        result['plan_min_clearance_box'] = plan_clearance_box
        result['plan_footprint_min_clearance_m'] = (
            round(plan_footprint_clearance, 4)
            if math.isfinite(plan_footprint_clearance) else None
        )
        result['plan_footprint_min_clearance_box'] = plan_footprint_box
        result['plan_last'] = last_plan
        result['plans'] = plans
        result['trajectory'] = trajectory
        result['odom_messages'] = node.odom_count
        result['clock_messages'] = node.clock_count
        result['plan_messages'] = node.plan_count
        result['scan_messages'] = node.scan_count
        result['scan_forward_min_range_m'] = (
            round(node.scan_forward_min, 4)
            if math.isfinite(node.scan_forward_min) else None
        )
        result['scan_forward_close_max'] = node.scan_forward_close_max
        result['scan_forward_ranges_sample'] = node.scan_forward_ranges
        result['cmd_counts'] = dict(node.cmd_counts)
        result['cmd_nonzero'] = dict(node.cmd_nonzero)
        result['max_cmd_linear_mps'] = dict(node.max_cmd_linear)
        chain_ok = all(
            node.cmd_nonzero[topic] > 0 for topic in CHAIN_TOPICS
        )
        result['command_path'] = bool(args.command_path)
        result['chain_ok'] = bool(chain_ok) if args.command_path else None

        completed_ok = status == GoalStatus.STATUS_SUCCEEDED
        success = (
            completed_ok and not collision
            and goal_error <= args.success_tolerance
            and (chain_ok or not args.command_path)
        )
        if timeout_outcome is not None:
            outcome = timeout_outcome
        elif status is None:
            outcome = 'no_result'
        elif status != GoalStatus.STATUS_SUCCEEDED:
            outcome = STATUS_NAMES.get(status, f'failed:{status}')
        elif collision:
            outcome = 'collision'
        elif goal_error > args.success_tolerance:
            outcome = 'goal_error'
        elif args.command_path and not chain_ok:
            outcome = 'command_path_failed'
        else:
            outcome = 'success'
        result['success'] = bool(success)
        result['outcome'] = outcome
        result['detail'] = (
            f'outcome={outcome} sim={sim_elapsed:.2f}s '
            f'goal_err={goal_error:.3f}m clearance={min_clearance:.3f}m'
            + (f' chain={chain_ok}' if args.command_path else '')
        )

    except Aborted as exc:
        result['outcome'] = exc.outcome
        result['detail'] = exc.detail
    except Exception as exc:  # keep a result artifact even on harness failure
        result['outcome'] = 'error'
        result['detail'] = f'{type(exc).__name__}: {exc}'
        result['traceback'] = traceback.format_exc()
    finally:
        try:
            if goal_handle is not None and not goal_sent:
                pass
            elif goal_handle is not None and result_future is not None \
                    and not result_future.done():
                try:
                    cancel_future = goal_handle.cancel_goal_async()
                    spin_future(node, cancel_future, 3.0)
                except Exception:
                    pass
            try:
                zero_pub = node.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
                for _ in range(8):
                    msg = TwistStamped()
                    msg.header.stamp = node.get_clock().now().to_msg()
                    zero_pub.publish(msg)
                    rclpy.spin_once(node, timeout_sec=0.05)
            except Exception:
                pass
        finally:
            stop_processes([nav_proc, safety_proc, cliff_proc, sim_proc])
            for handle in (nav_handle, safety_handle, cliff_handle, sim_handle):
                if handle is not None:
                    try:
                        handle.close()
                    except OSError:
                        pass
            try:
                node.destroy_node()
            finally:
                rclpy.shutdown()

    if result['outcome'] != 'success':
        result['sim_log_tail'] = tail_lines(sim_log)
        result['nav_log_tail'] = tail_lines(nav_log)
        for key in ('safety', 'cliff'):
            path = result.get('log_files', {}).get(key)
            if path:
                result[f'{key}_log_tail'] = tail_lines(path, 40)

    result_path.write_text(
        json.dumps(result, indent=2, sort_keys=True) + '\n'
    )
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--outdir', default='nav_eval_out',
                        help='Directory for logs, overlay, world and result.json')
    parser.add_argument('--overlay', default=None,
                        help='Base Nav2 YAML overlay file')
    parser.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                        help='Dotted Nav2 parameter override; repeatable')
    parser.add_argument('--world', default=None,
                        help='Use an existing SDF world (requires --scenario-json)')
    parser.add_argument('--scenario-json', default=None,
                        help='Wall metadata JSON for --world')
    parser.add_argument('--sim-ready-timeout', type=float, default=240.0,
                        help='Wall seconds allowed for simulation readiness')
    parser.add_argument('--nav-ready-timeout', type=float, default=240.0,
                        help='Wall seconds allowed for Nav2 lifecycle activation')
    parser.add_argument('--sim-timeout', type=float, default=100.0,
                        help='Simulation seconds allowed after goal acceptance')
    parser.add_argument('--wall-timeout', type=float, default=420.0,
                        help='Wall seconds allowed after goal acceptance')
    parser.add_argument('--pre-spin-deg', type=float, default=0.0,
                        help='Degrees to rotate in place before sending the goal')
    parser.add_argument('--command-path', action='store_true',
                        help='Route Nav2 through twist_mux, Collision Monitor and '
                             'drive_safety_gate instead of direct diff-drive input')
    parser.add_argument('--success-tolerance', type=float, default=0.35,
                        help='Maximum final XY error (m) counted as success')
    parser.add_argument('--fail-on-unsuccessful', action='store_true',
                        help='Exit 1 unless the run outcome is success')
    _add_scenario_args(parser)
    args = parser.parse_args(argv)

    result = run_evaluation(args)
    print(json.dumps({
        'outcome': result['outcome'],
        'success': result['success'],
        'detail': result['detail'],
        'result': str(Path(args.outdir).resolve() / 'result.json'),
    }, indent=2), flush=True)
    if args.fail_on_unsuccessful and not result['success']:
        return 1
    return 0 if result['outcome'] not in ('error',) else 2


if __name__ == '__main__':
    sys.exit(main())
