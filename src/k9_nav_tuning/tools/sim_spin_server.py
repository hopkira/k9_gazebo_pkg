#!/usr/bin/env python3
"""Minimal Nav2-compatible /spin action server for the follow simulation.

Production K9 runs Nav2's behavior_server which provides /spin. The
ground-truth follow runtime is headless and does not launch the full Nav2
navigation stack, so this node supplies the same action interface for
stationary TURN_ABOUT / TURN_LEFT / TURN_RIGHT commands. It publishes stamped
Twist commands on /cmd_vel_nav, which still traverses twist_mux, Collision
Monitor and drive_safety_gate.
"""
from __future__ import annotations

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import Spin
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


def _normalise(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _stamp_seconds(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


class SimSpinServer(Node):
    def __init__(self) -> None:
        super().__init__("sim_spin_server")
        self.declare_parameter("max_angular_speed_radps", 0.40)
        self.declare_parameter("heading_gain_s_inv", 2.5)
        self.declare_parameter("tolerance_rad", 0.02)
        self.declare_parameter("min_angular_speed_radps", 0.05)
        self.max_angular = abs(float(
            self.get_parameter("max_angular_speed_radps").value
        ))
        self.heading_gain = float(
            self.get_parameter("heading_gain_s_inv").value
        )
        self.tolerance = abs(float(
            self.get_parameter("tolerance_rad").value
        ))
        self.min_angular = abs(float(
            self.get_parameter("min_angular_speed_radps").value
        ))

        self._odom_yaw = None
        self._odom_stamp_s = None
        self._executing = False
        group = ReentrantCallbackGroup()
        self.create_subscription(
            Odometry, "/odom", self._on_odom, 10,
            callback_group=group,
        )
        self.cmd_pub = self.create_publisher(
            TwistStamped, "/cmd_vel_nav", 10
        )
        self.server = ActionServer(
            self,
            Spin,
            "/spin",
            execute_callback=self._execute,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=group,
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        yaw = _yaw_from_quaternion(msg.pose.pose.orientation)
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        if math.isfinite(yaw):
            self._odom_yaw = yaw
            self._odom_stamp_s = stamp

    def _goal_callback(self, _goal_request) -> GoalResponse:
        if self._executing:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _publish_spin(self, w: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def _finish(
        self, goal_handle, status: int, error: str = ""
    ) -> Spin.Result:
        self._publish_spin(0.0)
        result = Spin.Result()
        if hasattr(result, "error_msg"):
            result.error_msg = error
        if status == GoalStatus.STATUS_SUCCEEDED:
            goal_handle.succeed()
        elif status == GoalStatus.STATUS_CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        self._executing = False
        return result

    def _execute(self, goal_handle) -> Spin.Result:
        self._executing = True
        self.get_logger().info(
            "sim spin goal: target_yaw="
            f"{float(goal_handle.request.target_yaw):.3f}"
        )
        # Wait for a fresh odometry sample before capturing the start yaw.
        wait_deadline = time.monotonic() + 2.0
        while time.monotonic() < wait_deadline:
            now_s = self._now_s()
            if (
                self._odom_yaw is not None
                and self._odom_stamp_s is not None
                and 0.0 <= now_s - self._odom_stamp_s <= 0.5
            ):
                break
            if goal_handle.is_cancel_requested:
                return self._finish(
                    goal_handle, GoalStatus.STATUS_CANCELED, "canceled"
                )
            time.sleep(0.02)
        else:
            return self._finish(
                goal_handle, GoalStatus.STATUS_ABORTED,
                "no fresh odometry",
            )

        start_yaw = float(self._odom_yaw)
        target_yaw = _normalise(
            start_yaw + float(goal_handle.request.target_yaw)
        )
        allowance = goal_handle.request.time_allowance
        timeout_s = float(allowance.sec) + float(allowance.nanosec) * 1e-9
        start_time = self._now_s()

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return self._finish(
                    goal_handle, GoalStatus.STATUS_CANCELED, "canceled"
                )
            now_s = self._now_s()
            if timeout_s > 0.0 and now_s - start_time >= timeout_s:
                return self._finish(
                    goal_handle, GoalStatus.STATUS_ABORTED,
                    "spin timed out",
                )
            if (
                self._odom_yaw is None
                or self._odom_stamp_s is None
                or now_s - self._odom_stamp_s > 0.5
            ):
                return self._finish(
                    goal_handle, GoalStatus.STATUS_ABORTED,
                    "odometry stale",
                )
            error = _normalise(target_yaw - float(self._odom_yaw))
            if abs(error) <= self.tolerance:
                return self._finish(
                    goal_handle, GoalStatus.STATUS_SUCCEEDED
                )
            w = self.heading_gain * error
            if abs(w) < self.min_angular:
                w = math.copysign(self.min_angular, error)
            w = max(-self.max_angular, min(self.max_angular, w))
            self._publish_spin(w)
            time.sleep(0.05)
        return self._finish(
            goal_handle, GoalStatus.STATUS_ABORTED, "shutdown"
        )

    def destroy_node(self):
        if self.server is not None:
            self.server.destroy()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = SimSpinServer()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node._publish_spin(0.0)
            except Exception:
                pass
            node.destroy_node()
        if executor is not None:
            executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
