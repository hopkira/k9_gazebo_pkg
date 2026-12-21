#!/usr/bin/env python3
"""Simulated moving follow-me target with synthetic five-anchor UWB ranges.

Publishes:
  /k9/follow/target_pose  geometry_msgs/PoseStamped in odom (ground truth)
  /k9/uwb/ranges          k9_interfaces_pkg/UwbRanges, compatible with
                          k9_tracker_pkg/uwb_position_node

The target follows DEFAULT_ROUTE from follow_scenario.py. The ranges use the
real uwb_*_link TF positions from the robot description, so the existing UWB
solver can be exercised without a Gazebo UWB sensor model.
"""
from __future__ import annotations

import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener

from k9_interfaces_pkg.msg import UwbRanges

from follow_scenario import (
    ANCHOR_FRAMES,
    ANCHOR_IDS,
    FollowRoute,
    synthetic_ranges,
    world_to_base,
)


def _yaw_to_quaternion(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class FollowTargetSim(Node):
    def __init__(self) -> None:
        super().__init__("follow_target_sim")

        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("range_sigma_m", 0.03)
        self.declare_parameter("tag_height_m", 0.65)
        self.declare_parameter("max_range_m", 12.0)
        self.declare_parameter("seed", 7)

        rate_hz = float(self.get_parameter("rate_hz").value)
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError("rate_hz must be finite and positive")
        self.range_sigma_m = float(
            self.get_parameter("range_sigma_m").value
        )
        self.tag_height_m = float(
            self.get_parameter("tag_height_m").value
        )
        self.max_range_m = float(
            self.get_parameter("max_range_m").value
        )
        self.rng = random.Random(int(self.get_parameter("seed").value))
        if not math.isfinite(self.range_sigma_m) or self.range_sigma_m < 0.0:
            raise ValueError("range_sigma_m must be finite and non-negative")
        if not math.isfinite(self.tag_height_m):
            raise ValueError("tag_height_m must be finite")
        if not math.isfinite(self.max_range_m) or self.max_range_m <= 0.0:
            raise ValueError("max_range_m must be finite and positive")

        self.route = FollowRoute()
        self.start_s = None
        self.robot_pose = None
        self.block_index = 0
        self.sync_epoch = time.time_ns() & 0xffffffff

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.target_pub = self.create_publisher(
            PoseStamped, "/k9/follow/target_pose", 10
        )
        self.uwb_pub = self.create_publisher(
            UwbRanges, "/k9/uwb/ranges", 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self._on_odom, 10
        )
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            "follow_target_sim ready: /k9/follow/target_pose and "
            "/k9/uwb/ranges"
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        x = float(p.x)
        y = float(p.y)
        yaw = _yaw_from_quaternion(q)
        if all(math.isfinite(v) for v in (x, y, yaw)):
            self.robot_pose = (x, y, yaw)

    def _anchor_positions_base(self):
        anchors = []
        for frame in ANCHOR_FRAMES:
            try:
                tf = self.tf_buffer.lookup_transform(
                    "base_link", frame, Time()
                )
            except TransformException as exc:
                self.get_logger().warning(
                    f"waiting for base_link -> {frame}: {exc}",
                    throttle_duration_sec=5.0,
                )
                return None
            t = tf.transform.translation
            anchors.append((float(t.x), float(t.y), float(t.z)))
        return anchors

    def _tick(self) -> None:
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        if self.start_s is None:
            self.start_s = now_s
        sample = self.route.sample(now_s - self.start_s)

        target = PoseStamped()
        target.header.stamp = now.to_msg()
        target.header.frame_id = "odom"
        target.pose.position.x = float(sample.x_m)
        target.pose.position.y = float(sample.y_m)
        target.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quaternion(sample.yaw_rad)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw
        self.target_pub.publish(target)

        if self.robot_pose is None:
            return
        anchors = self._anchor_positions_base()
        if anchors is None:
            return

        rx, ry, ryaw = self.robot_pose
        tx, ty = world_to_base(
            sample.x_m, sample.y_m, rx, ry, ryaw
        )
        ranges = synthetic_ranges(
            tx,
            ty,
            anchors,
            tag_height_m=self.tag_height_m,
            sigma_m=self.range_sigma_m,
            rng=self.rng,
            max_range_m=self.max_range_m,
        )
        msg = UwbRanges()
        msg.header.stamp = target.header.stamp
        msg.header.frame_id = "base_link"
        msg.block_index = self.block_index
        msg.sync_epoch = int(self.sync_epoch)
        msg.responder_ids = list(ANCHOR_IDS)
        msg.ranges_m = [float(r) for r in ranges]
        self.uwb_pub.publish(msg)
        self.block_index = (self.block_index + 1) & 0xffffffff


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FollowTargetSim()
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
