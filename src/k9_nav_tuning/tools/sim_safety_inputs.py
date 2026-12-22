#!/usr/bin/env python3
"""Simulation stand-ins for cliff state and clean LD06 collision input.

Publishes six fresh CLEAR cliff codes so the production drive safety gate can
run unchanged in Gazebo. Tests can override the vector on
`/k9/sim_safety/cliff_override` (UInt8MultiArray, values 0..3) to exercise the
cliff interlock.

Also republishes `/scan` as `/k9/sim/safety_scan` after applying the simulated
near-field cutoff and, while following, removing the co-following person from
the LD06 returns used by Collision Monitor. Forward blind-wedge coverage comes
from the real simulated OAK-D `/oak/points` -> floor filter -> `/oak/obstacles`
path, not from an LD06 stand-in. Walls and all other obstacles remain hard
obstacles in both the LD06 collision scan and `/oak/obstacles`.
"""
from __future__ import annotations

import copy
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
)
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros
from std_msgs.msg import UInt8MultiArray


def _stamp_seconds(header) -> float:
    stamp = header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class SimSafetyInputs(Node):
    def __init__(self) -> None:
        super().__init__("sim_safety_inputs")
        rate_hz = float(self.declare_parameter("rate_hz", 20.0).value)
        if not (rate_hz > 0.0):
            raise ValueError("rate_hz must be positive")
        self.scan_min_range_m = float(
            self.declare_parameter("scan_min_range_m", 0.35).value
        )
        if (
            not math.isfinite(self.scan_min_range_m)
            or self.scan_min_range_m <= 0.0
        ):
            raise ValueError("scan_min_range_m must be finite and positive")
        self.mask_follow_target = bool(
            self.declare_parameter("mask_follow_target", True).value
        )
        self.target_mask_radius_m = float(
            self.declare_parameter("target_mask_radius_m", 0.55).value
        )
        self.target_timeout_s = float(
            self.declare_parameter("target_timeout_s", 0.60).value
        )
        if (
            not math.isfinite(self.target_mask_radius_m)
            or self.target_mask_radius_m < 0.0
            or not math.isfinite(self.target_timeout_s)
            or self.target_timeout_s <= 0.0
        ):
            raise ValueError("invalid follow target mask parameters")
        self.laser_x_m = float(
            self.declare_parameter("laser_x_m", -0.112).value
        )
        self.robot_pose = None
        self.robot_stamp_s = None
        self.target_pose = None
        self.target_stamp_s = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.states = [0] * 6
        self.pub = self.create_publisher(
            UInt8MultiArray, "/k9/cliff/states", 10
        )
        self.safety_scan_pub = self.create_publisher(
            LaserScan, "/k9/sim/safety_scan", qos_profile_sensor_data
        )
        oak_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.safety_oak_pub = self.create_publisher(
            PointCloud2, "/k9/sim/safety_oak_obstacles", oak_qos
        )
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self._on_scan, qos_profile_sensor_data
        )
        self.oak_sub = self.create_subscription(
            PointCloud2, "/oak/obstacles", self._on_oak, oak_qos
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        self.target_sub = self.create_subscription(
            PoseStamped, "/k9/follow/target_pose", self._on_target, 10
        )
        self.override_sub = self.create_subscription(
            UInt8MultiArray, "/k9/sim_safety/cliff_override",
            self._on_override, 10
        )
        self.timer = self.create_timer(1.0 / rate_hz, self._publish)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        self.robot_pose = (
            float(p.x), float(p.y), _yaw_from_quaternion(q)
        )
        self.robot_stamp_s = stamp

    def _on_target(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        self.target_pose = (
            float(p.x), float(p.y), _yaw_from_quaternion(q)
        )
        self.target_stamp_s = stamp

    def _target_in_laser(self, now_s: float):
        if (
            not self.mask_follow_target
            or self.target_pose is None
            or self.robot_pose is None
        ):
            return None
        if now_s - self.target_stamp_s > self.target_timeout_s:
            return None
        if now_s - self.robot_stamp_s > self.target_timeout_s:
            return None
        tx, ty, _ = self.target_pose
        rx, ry, ryaw = self.robot_pose
        dx, dy = tx - rx, ty - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        base_x = c * dx + s * dy
        base_y = -s * dx + c * dy
        return base_x - self.laser_x_m, base_y

    def _mask_target(self, ranges, msg, target_laser):
        if target_laser is None:
            return list(ranges)
        angle_min = float(msg.angle_min)
        inc = float(msg.angle_increment)
        tx, ty = target_laser
        radius = self.target_mask_radius_m
        out = []
        for i, raw in enumerate(ranges):
            if not math.isfinite(raw):
                out.append(math.nan)
                continue
            angle = angle_min + i * inc
            x = raw * math.cos(angle)
            y = raw * math.sin(angle)
            if math.hypot(x - tx, y - ty) <= radius:
                out.append(math.nan)
            else:
                out.append(raw)
        return out

    def _on_scan(self, msg: LaserScan) -> None:
        filtered = copy.deepcopy(msg)
        cutoff = max(self.scan_min_range_m, float(msg.range_min))
        filtered.range_min = cutoff
        now_s = self.get_clock().now().nanoseconds * 1e-9
        target_laser = self._target_in_laser(now_s)
        ranges = [
            math.nan if not math.isfinite(r) or r < cutoff else r
            for r in msg.ranges
        ]
        filtered.ranges = self._mask_target(
            ranges, msg, target_laser
        )
        self.safety_scan_pub.publish(filtered)

    def _target_in_base(self, now_s: float):
        if (
            not self.mask_follow_target
            or self.target_pose is None
            or self.robot_pose is None
        ):
            return None
        if now_s - self.target_stamp_s > self.target_timeout_s:
            return None
        if now_s - self.robot_stamp_s > self.target_timeout_s:
            return None
        tx, ty, _ = self.target_pose
        rx, ry, ryaw = self.robot_pose
        dx, dy = tx - rx, ty - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        return c * dx + s * dy, -s * dx + c * dy

    @staticmethod
    def _quat_matrix(q):
        x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
        return np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
            [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
        ])

    def _on_oak(self, msg: PointCloud2) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        target_base = self._target_in_base(now_s)
        try:
            tf = self.tf_buffer.lookup_transform(
                "base_link", msg.header.frame_id, msg.header.stamp
            )
        except Exception as exc:
            self.get_logger().warning(
                f"waiting for base_link <- {msg.header.frame_id}: {exc}",
                throttle_duration_sec=2.0,
            )
            return
        points = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), skip_nans=True
        ).reshape(-1, 3)
        if len(points) == 0:
            self.safety_oak_pub.publish(msg)
            return
        rot = self._quat_matrix(tf.transform.rotation)
        trans = tf.transform.translation
        base = points @ rot.T + np.array(
            [float(trans.x), float(trans.y), float(trans.z)]
        )
        # The simulated OAK is mounted inside the shell and sees the robot's
        # own nose/head inside the footprint. Remove those self-returns; a
        # real robot needs the same self-filter on its depth camera.
        self_return = (
            (base[:, 0] > -0.60)
            & (base[:, 0] < 0.54)
            & (np.abs(base[:, 1]) < 0.30)
        )
        keep = ~self_return
        if target_base is not None:
            keep &= np.hypot(
                base[:, 0] - target_base[0],
                base[:, 1] - target_base[1],
            ) > self.target_mask_radius_m
        kept = np.ascontiguousarray(points[keep], dtype=np.float32)
        out = point_cloud2.create_cloud_xyz32(msg.header, kept)
        self.safety_oak_pub.publish(out)

    def _on_override(self, msg: UInt8MultiArray) -> None:
        values = [int(v) for v in msg.data]
        if len(values) != 6 or any(v < 0 or v > 3 for v in values):
            self.get_logger().warning(
                f"ignoring invalid cliff override: {values!r}"
            )
            return
        if values != self.states:
            self.states = values
            self.get_logger().info(f"sim cliff states -> {self.states}")

    def _publish(self) -> None:
        msg = UInt8MultiArray()
        msg.data = list(self.states)
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = SimSafetyInputs()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
