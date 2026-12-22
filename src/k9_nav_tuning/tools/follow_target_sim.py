#!/usr/bin/env python3
"""Simulated moving follow-me target with synthetic five-anchor UWB ranges.

Publishes:
  /k9/uwb/ranges          k9_interfaces_pkg/UwbRanges, compatible with
                          k9_tracker_pkg/uwb_position_node
  /k9/follow/target_pose  optional geometry_msgs/PoseStamped in odom
                          (ground truth; disabled by the follow launch)

The target follows DEFAULT_ROUTE from follow_scenario.py. The ranges use the
real uwb_*_link TF positions from the robot description, so the existing UWB
solver can be exercised without a Gazebo UWB sensor model.
"""
from __future__ import annotations

import math
import random
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformException, TransformListener

from k9_interfaces_pkg.msg import UwbRanges

from follow_scenario import (
    ANCHOR_FRAMES,
    ANCHOR_IDS,
    FollowRoute,
    normalise_angle,
    route_for_name,
    synthetic_ranges,
    world_to_base,
)
from uwb_sim_model import SurveyUwbSimulator, right_pocket_tag


def _yaw_to_quaternion(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _message_stamp_seconds(header) -> float:
    stamp = header.stamp
    sec = float(getattr(stamp, "sec", 0))
    nsec = float(getattr(stamp, "nsec", getattr(stamp, "nanosec", 0)))
    return sec + nsec * 1e-9


class FollowTargetSim(Node):
    def __init__(self) -> None:
        super().__init__("follow_target_sim")

        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("uwb_rate_hz", 5.0)
        self.declare_parameter("publish_target_pose", True)
        self.declare_parameter("route_name", "open_room")
        self.declare_parameter("uwb_model", "survey_006")
        self.declare_parameter("range_sigma_m", 0.03)
        self.declare_parameter("tag_height_m", 0.65)
        self.declare_parameter("right_pocket_offset_m", 0.20)
        self.declare_parameter("max_range_m", 12.0)
        self.declare_parameter("seed", 7)
        self.declare_parameter("auto_start", True)
        self.declare_parameter("move_gazebo_model", False)
        self.declare_parameter("gazebo_world", "k9_doorway")
        self.declare_parameter("gazebo_model", "follow_target_person")
        self.declare_parameter("gazebo_pose_timeout_ms", 100)
        self.declare_parameter("gazebo_pose_rate_hz", 20.0)

        rate_hz = float(self.get_parameter("rate_hz").value)
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError("rate_hz must be finite and positive")
        uwb_rate_hz = float(self.get_parameter("uwb_rate_hz").value)
        if not math.isfinite(uwb_rate_hz) or uwb_rate_hz <= 0.0:
            raise ValueError("uwb_rate_hz must be finite and positive")
        self.uwb_model = str(
            self.get_parameter("uwb_model").value
        ).strip().lower() or "survey_006"
        if self.uwb_model not in ("survey_006", "gaussian"):
            raise ValueError(
                "uwb_model must be 'survey_006' or 'gaussian'"
            )
        self.range_sigma_m = float(
            self.get_parameter("range_sigma_m").value
        )
        self.tag_height_m = float(
            self.get_parameter("tag_height_m").value
        )
        self.right_pocket_offset_m = float(
            self.get_parameter("right_pocket_offset_m").value
        )
        self.max_range_m = float(
            self.get_parameter("max_range_m").value
        )
        self.rng = random.Random(int(self.get_parameter("seed").value))
        seed = int(self.get_parameter("seed").value)
        if not math.isfinite(self.range_sigma_m) or self.range_sigma_m < 0.0:
            raise ValueError("range_sigma_m must be finite and non-negative")
        if not math.isfinite(self.tag_height_m):
            raise ValueError("tag_height_m must be finite")
        if not math.isfinite(self.right_pocket_offset_m):
            raise ValueError("right_pocket_offset_m must be finite")
        if not math.isfinite(self.max_range_m) or self.max_range_m <= 0.0:
            raise ValueError("max_range_m must be finite and positive")
        self.uwb_sim = (
            SurveyUwbSimulator(
                seed=seed,
                tag_height_m=self.tag_height_m,
                max_range_m=self.max_range_m,
                right_pocket_offset_m=self.right_pocket_offset_m,
            )
            if self.uwb_model == "survey_006" else None
        )

        self.route_name = str(
            self.get_parameter("route_name").value
        ).strip() or "open_room"
        self.publish_target_pose = bool(
            self.get_parameter("publish_target_pose").value
        )
        self.route = route_for_name(self.route_name)
        self.started = bool(self.get_parameter("auto_start").value)
        self.start_s = None
        self.robot_pose = None
        self.block_index = 0

        self.move_gazebo_model = bool(
            self.get_parameter("move_gazebo_model").value
        )
        self.gazebo_world = str(
            self.get_parameter("gazebo_world").value
        ).strip()
        self.gazebo_model = str(
            self.get_parameter("gazebo_model").value
        ).strip()
        self.gazebo_pose_timeout_ms = int(
            self.get_parameter("gazebo_pose_timeout_ms").value
        )
        if self.gazebo_pose_timeout_ms <= 0:
            raise ValueError("gazebo_pose_timeout_ms must be positive")
        self.gazebo_pose_rate_hz = float(
            self.get_parameter("gazebo_pose_rate_hz").value
        )
        if (
            not math.isfinite(self.gazebo_pose_rate_hz)
            or self.gazebo_pose_rate_hz <= 0.0
        ):
            raise ValueError("gazebo_pose_rate_hz must be finite and positive")
        self._gz_node = None
        self._gz_synced = False
        self._gz_true_robot_pose = None
        self._gz_pose_type = None
        self._gz_bool_type = None
        self._gz_pose_service = ""
        self._odom_history = []
        self._odom_lock = threading.Lock()
        self._world_to_odom = None
        self._latest_true_pose = None
        self._last_correction_stamp = -1.0
        if self.move_gazebo_model:
            if not self.gazebo_world or not self.gazebo_model:
                raise ValueError("gazebo_world and gazebo_model must be non-empty")
            try:
                import gz.transport as gz_transport
                from gz.msgs.pose_pb2 import Pose as GazeboPose
                from gz.msgs.pose_v_pb2 import Pose_V as GazeboPoseV
                from gz.msgs.boolean_pb2 import Boolean as GazeboBoolean
            except ImportError as exc:
                raise RuntimeError(
                    "move_gazebo_model requires the Gazebo Python transport "
                    "and message bindings"
                ) from exc
            self._gz_node = gz_transport.Node()
            self._gz_pose_node = gz_transport.Node()
            self._gz_pose_type = GazeboPose
            self._gz_bool_type = GazeboBoolean
            self._gz_pose_service = f"/world/{self.gazebo_world}/set_pose"
            self._gz_pose_node.subscribe(
                GazeboPoseV,
                f"/world/{self.gazebo_world}/pose/info",
                self._on_gz_pose_info,
            )
            self._gz_lock = threading.Lock()
            self._gz_pending_pose = None
            self._gz_stop = threading.Event()
            self._gz_worker = threading.Thread(
                target=self._gz_sync_loop,
                name="gazebo_person_sync",
                daemon=True,
            )
            self._gz_worker.start()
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
        self.start_sub = self.create_subscription(
            Bool, "/k9/follow/start", self._on_start, 10
        )
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.uwb_timer = self.create_timer(
            1.0 / uwb_rate_hz, self._tick_uwb
        )
        if self.move_gazebo_model:
            self.gazebo_pose_timer = self.create_timer(
                1.0 / self.gazebo_pose_rate_hz, self._tick_gazebo_pose
            )
        self.get_logger().info(
            "follow_target_sim ready: "
            + (
                "/k9/follow/target_pose and "
                if self.publish_target_pose else ""
            )
            + f"/k9/uwb/ranges ({self.uwb_model} at {uwb_rate_hz:.1f} Hz)"
            + (
                f"; moving Gazebo model {self.gazebo_model!r}"
                if self.move_gazebo_model else ""
            )
        )

    def _on_start(self, msg: Bool) -> None:
        if msg.data and not self.started:
            self.started = True
            self.start_s = None

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        x = float(p.x)
        y = float(p.y)
        yaw = _yaw_from_quaternion(q)
        if all(math.isfinite(v) for v in (x, y, yaw)):
            self.robot_pose = (x, y, yaw)
            stamp = _message_stamp_seconds(msg.header)
            if stamp > 0.0:
                with self._odom_lock:
                    self._odom_history.append((stamp, x, y, yaw))
                    del self._odom_history[:-250]

    def _odom_at(self, stamp_s: float):
        with self._odom_lock:
            history = list(self._odom_history)
        if not history:
            return None
        if stamp_s <= history[0][0]:
            return history[0][1:]
        if stamp_s >= history[-1][0]:
            return history[-1][1:]
        for (t0, x0, y0, yaw0), (t1, x1, y1, yaw1) in zip(
            history, history[1:]
        ):
            if t0 <= stamp_s <= t1:
                span = max(1e-9, t1 - t0)
                u = (stamp_s - t0) / span
                return (
                    x0 + (x1 - x0) * u,
                    y0 + (y1 - y0) * u,
                    normalise_angle(yaw0 + normalise_angle(yaw1 - yaw0) * u),
                )
        return history[-1][1:]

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

    def _on_gz_pose_info(self, msg) -> None:
        stamp_s = _message_stamp_seconds(msg.header)
        for pose in msg.pose:
            if pose.name == "k9_robot":
                q = pose.orientation
                yaw = _yaw_from_quaternion(q)
                values = (
                    float(pose.position.x),
                    float(pose.position.y),
                    yaw,
                )
                if all(math.isfinite(v) for v in values):
                    first = self._gz_true_robot_pose is None
                    self._gz_true_robot_pose = values
                    self._latest_true_pose = (stamp_s, values)
                    if first:
                        self.get_logger().info(
                            "Gazebo true K9 pose available: using it for "
                            "relative ground-truth target pose"
                        )
                break

    def _update_world_to_odom(self) -> None:
        """Pair true and wheel poses at the same stamp for a smooth target."""
        if self._latest_true_pose is None:
            return
        stamp_s, true_pose = self._latest_true_pose
        if stamp_s <= 0.0 or stamp_s <= self._last_correction_stamp:
            return
        with self._odom_lock:
            if not self._odom_history:
                return
            latest_odom_stamp = self._odom_history[-1][0]
        if abs(latest_odom_stamp - stamp_s) > 0.08:
            # Stale/out-of-order pose stamp: skip this sample rather than
            # corrupting the correction with a mismatched wheel pose.
            self._last_correction_stamp = stamp_s
            return
        odom_pose = self._odom_at(stamp_s)
        if odom_pose is None:
            self._last_correction_stamp = stamp_s
            return
        tx, ty, tyaw = true_pose
        ox, oy, oyaw = odom_pose
        yaw_offset = normalise_angle(oyaw - tyaw)
        c, s = math.cos(yaw_offset), math.sin(yaw_offset)
        new_cx = ox - (c * tx - s * ty)
        new_cy = oy - (s * tx + c * ty)
        self._last_correction_stamp = stamp_s
        old = self._world_to_odom
        if old is None:
            self._world_to_odom = (new_cx, new_cy, yaw_offset)
            return
        if (
            math.hypot(new_cx - old[0], new_cy - old[1]) > 0.30
            or abs(normalise_angle(yaw_offset - old[2])) > 0.30
        ):
            # Reject implausible single-sample correction jumps.
            return
        alpha = 0.25
        self._world_to_odom = (
            old[0] + alpha * (new_cx - old[0]),
            old[1] + alpha * (new_cy - old[1]),
            normalise_angle(
                old[2] + alpha * normalise_angle(yaw_offset - old[2])
            ),
        )

    def _route_sample(self, now_s: float):
        if not self.started:
            return self.route.sample(0.0)
        if self.start_s is None:
            self.start_s = now_s
        return self.route.sample(now_s - self.start_s)

    def _target_in_odom_frame(self, sample):
        """Map the true target world pose into odom via a time-paired drift correction.

        Recomputing the transform from the latest asynchronous true robot
        pose causes sawtooth motion whenever pose/info updates slower than
        wheel odometry (e.g. Jazzy). Pairing both streams at the true-pose
        timestamp keeps the world->odom correction smooth and preserves the
        exact relative target pose.
        """
        correction = self._world_to_odom
        if correction is None:
            return sample.x_m, sample.y_m, sample.yaw_rad
        cx, cy, cyaw = correction
        c, s = math.cos(cyaw), math.sin(cyaw)
        return (
            cx + c * sample.x_m - s * sample.y_m,
            cy + s * sample.x_m + c * sample.y_m,
            normalise_angle(sample.yaw_rad + cyaw),
        )

    def _tick_gazebo_pose(self) -> None:
        if self._gz_node is None:
            return
        now_s = self.get_clock().now().nanoseconds * 1e-9
        sample = self._route_sample(now_s)
        pose = self._gz_pose_type()
        pose.name = self.gazebo_model
        pose.position.x = float(sample.x_m)
        pose.position.y = float(sample.y_m)
        pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quaternion(sample.yaw_rad)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        # Keep only the newest desired pose; the worker performs blocking
        # Gazebo service requests off the ROS executor so target_pose and UWB
        # updates never stall behind a slow or timed-out set_pose call.
        with self._gz_lock:
            self._gz_pending_pose = pose

    def _gz_sync_loop(self) -> None:
        while not self._gz_stop.is_set():
            with self._gz_lock:
                pose = self._gz_pending_pose
                self._gz_pending_pose = None
            if pose is None:
                self._gz_stop.wait(0.005)
                continue
            try:
                ok, response = self._gz_node.request(
                    self._gz_pose_service,
                    pose,
                    self._gz_pose_type,
                    self._gz_bool_type,
                    self.gazebo_pose_timeout_ms,
                )
            except Exception as exc:
                self.get_logger().warning(
                    f"Gazebo person pose update failed: {exc}",
                    throttle_duration_sec=2.0,
                )
                continue
            if not ok or (response is not None and not response.data):
                self.get_logger().warning(
                    f"Gazebo person cache miss: {self._gz_pose_service} "
                    f"for {self.gazebo_model!r} (ok={ok})",
                    throttle_duration_sec=2.0,
                )
                continue
            if not self._gz_synced:
                self._gz_synced = True
                self.get_logger().info(
                    f"Gazebo person pose sync active for "
                    f"{self.gazebo_model!r}"
                )

    def shutdown(self) -> None:
        if self._gz_node is not None:
            self._gz_stop.set()
            self._gz_worker.join(timeout=0.5)

    def _tick(self) -> None:
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        if self.move_gazebo_model:
            self._update_world_to_odom()
        sample = self._route_sample(now_s)
        if not self.publish_target_pose:
            return
        pose_x, pose_y, pose_yaw = self._target_in_odom_frame(sample)

        target = PoseStamped()
        target.header.stamp = now.to_msg()
        target.header.frame_id = "odom"
        target.pose.position.x = float(pose_x)
        target.pose.position.y = float(pose_y)
        target.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quaternion(pose_yaw)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw
        self.target_pub.publish(target)

    def _tick_uwb(self) -> None:
        if self.robot_pose is None:
            self.get_logger().warning(
                "waiting for /odom before publishing /k9/uwb/ranges",
                throttle_duration_sec=5.0,
            )
            return
        anchors = self._anchor_positions_base()
        if anchors is None:
            return
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        sample = self._route_sample(now_s)
        true_robot = self._gz_true_robot_pose
        if true_robot is not None:
            rx, ry, ryaw = true_robot
        else:
            rx, ry, ryaw = self.robot_pose
        tx, ty = world_to_base(
            sample.x_m, sample.y_m, rx, ry, ryaw
        )
        rel_yaw = normalise_angle(sample.yaw_rad - ryaw)
        if self.uwb_sim is not None:
            ranges = self.uwb_sim.sample(
                now_s, tx, ty, rel_yaw, anchors
            )
        else:
            tag_x, tag_y = right_pocket_tag(
                tx, ty, rel_yaw,
                right_offset_m=self.right_pocket_offset_m,
            )
            ranges = synthetic_ranges(
                tag_x,
                tag_y,
                anchors,
                tag_height_m=self.tag_height_m,
                sigma_m=self.range_sigma_m,
                rng=self.rng,
                max_range_m=self.max_range_m,
            )
        msg = UwbRanges()
        msg.header.stamp = now.to_msg()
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
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
