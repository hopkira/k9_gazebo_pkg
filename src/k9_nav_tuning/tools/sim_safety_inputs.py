#!/usr/bin/env python3
"""Simulation stand-in for K9's physical cliff state vector.

Publishes six fresh CLEAR cliff codes so the production drive safety gate can
run unchanged in Gazebo. Tests can override the vector on
`/k9/sim_safety/cliff_override` (UInt8MultiArray, values 0..3) to exercise the
cliff interlock.
"""
from __future__ import annotations

import copy
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8MultiArray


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
        self.states = [0] * 6
        self.pub = self.create_publisher(
            UInt8MultiArray, "/k9/cliff/states", 10
        )
        self.safety_scan_pub = self.create_publisher(
            LaserScan, "/k9/sim/safety_scan", qos_profile_sensor_data
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.override_sub = self.create_subscription(
            UInt8MultiArray,
            "/k9/sim_safety/cliff_override",
            self._on_override,
            10,
        )
        self.timer = self.create_timer(1.0 / rate_hz, self._publish)

    def _on_scan(self, msg: LaserScan) -> None:
        filtered = copy.deepcopy(msg)
        cutoff = max(self.scan_min_range_m, float(msg.range_min))
        filtered.range_min = cutoff
        filtered.ranges = [
            math.nan if not math.isfinite(r) or r < cutoff else r
            for r in msg.ranges
        ]
        self.safety_scan_pub.publish(filtered)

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
