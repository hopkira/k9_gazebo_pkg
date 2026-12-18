#!/usr/bin/env python3
"""Headless live smoke test for the K9 Gazebo simulation.

Verifies, on either ROS 2 Jazzy (Gazebo Harmonic) or Lyrical (Gazebo Jetty):
  * simulation clock advances;
  * joint_state_broadcaster, diff_drive_controller and ears_position_controller
    are all ACTIVE;
  * odometry, joint states, IMU, lidar, ear ToF and OAK point-cloud topics flow;
  * a bounded forward command moves the robot and zero/no command stops it.

Run with ROS_DOMAIN_ID=19 (isolated from the real robot on domain 9); the
wrapper docker/run_sim_ci.sh sets that up and starts the launch file.
"""
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node  # noqa: F401  (documents runtime type)
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2

if os.environ.get('ROS_DOMAIN_ID') != '19':
    raise SystemExit('sim_smoke requires ROS_DOMAIN_ID=19')

EXPECTED_CONTROLLERS = {
    'joint_state_broadcaster',
    'diff_drive_controller',
    'ears_position_controller',
}

TOPICS = {
    '/odom': Odometry,
    '/clock': Clock,
    '/joint_states': JointState,
    '/scan': LaserScan,
    '/l_ear/scan': LaserScan,
    '/r_ear/scan': LaserScan,
    '/k9/imu': Imu,
    '/oak/points': PointCloud2,
}

# Topics that prove the Gazebo <-> ROS bridge and the two filter nodes work.
BRIDGED_OR_FILTERED = (
    '/odom',
    '/joint_states',
    '/scan',
    '/l_ear/scan',
    '/r_ear/scan',
    '/k9/imu',
    '/oak/points',
)


def main():
    rclpy.init()
    node = rclpy.create_node(
        'k9_sim_smoke',
        parameter_overrides=[Parameter('use_sim_time', value=True)],
    )
    counts = {}
    last = {}

    def receive(topic, msg):
        counts[topic] = counts.get(topic, 0) + 1
        last[topic] = msg

    for topic, cls in TOPICS.items():
        node.create_subscription(
            cls, topic, lambda m, t=topic: receive(t, m),
            qos_profile_sensor_data,
        )

    pub = node.create_publisher(TwistStamped, '/cmd_vel_nav', 10)

    def publish(x=0.0, z=0.0):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = float(x)
        msg.twist.angular.z = float(z)
        pub.publish(msg)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def spin_sim(seconds, wall_limit=30.0):
        start_sim = node.get_clock().now().nanoseconds
        deadline = time.monotonic() + wall_limit
        while (node.get_clock().now().nanoseconds - start_sim) < seconds * 1e9:
            if time.monotonic() > deadline:
                raise AssertionError('simulation clock stalled')
            rclpy.spin_once(node, timeout_sec=0.05)

    def wait_for(predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(node, timeout_sec=0.1)
        raise AssertionError(f'timed out after {timeout:.0f}s waiting for {description}')

    def controller_states():
        try:
            proc = subprocess.run(
                ['ros2', 'control', 'list_controllers'],
                capture_output=True, text=True, timeout=15, check=False,
            )
        except Exception:
            return {}
        states = {}
        for line in proc.stdout.splitlines():
            if '[' not in line or not line.split():
                continue
            name = line.split('[', 1)[0].strip()
            if name in EXPECTED_CONTROLLERS:
                states[name] = line.split()[-1]
        return states

    def xy():
        pos = last['/odom'].pose.pose.position
        return pos.x, pos.y

    try:
        # 1. Simulation comes up and its clock advances.
        wait_for(
            lambda: '/odom' in last and '/clock' in last,
            240, 'odometry and /clock (Gazebo + spawner startup)',
        )
        spin_sim(2.0, wall_limit=60.0)

        # 2. Every controller reached ACTIVE.
        states = {}
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            states = controller_states()
            if all(states.get(name) == 'active' for name in EXPECTED_CONTROLLERS):
                break
            rclpy.spin_once(node, timeout_sec=0.2)
        else:
            raise AssertionError(
                f'controllers not all active before timeout: {states}'
            )

        # 3. Bridged, filtered and simulated sensor topics flow.
        wait_for(
            lambda: all(counts.get(topic, 0) > 0 for topic in BRIDGED_OR_FILTERED),
            180, 'sensor topics ' + ', '.join(BRIDGED_OR_FILTERED),
        )

        # 4. Bounded forward motion, then stop.
        start_x, _ = xy()
        sim_start = node.get_clock().now().nanoseconds
        wall_deadline = time.monotonic() + 60.0
        while (node.get_clock().now().nanoseconds - sim_start) < 4_000_000_000:
            if time.monotonic() > wall_deadline:
                raise AssertionError('sim clock stalled during forward motion')
            publish(x=0.10)
            rclpy.spin_once(node, timeout_sec=0.05)
        publish(0.0)
        spin_sim(1.0, wall_limit=30.0)
        end_x, _ = xy()
        forward_dx = end_x - start_x
        if forward_dx < 0.05:
            raise AssertionError(
                f'expected forward motion > 0.05 m, got {forward_dx:.3f} m'
            )

        stop_start_x, _ = xy()
        spin_sim(2.0, wall_limit=30.0)
        stop_end_x, _ = xy()
        stop_drift = abs(stop_end_x - stop_start_x)
        if stop_drift > 0.05:
            raise AssertionError(
                f'expected stop drift <= 0.05 m, got {stop_drift:.3f} m'
            )

        print(json.dumps({
            'controllers': states,
            'forward_dx_m': round(forward_dx, 3),
            'stop_drift_m': round(stop_drift, 3),
            'topic_counts': {k: counts.get(k, 0) for k in sorted(TOPICS)},
        }, indent=2, sort_keys=True), flush=True)
    finally:
        try:
            publish(0.0)
            spin_for(0.2)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'SMOKE TEST FAILED: {exc}', file=sys.stderr, flush=True)
        raise
