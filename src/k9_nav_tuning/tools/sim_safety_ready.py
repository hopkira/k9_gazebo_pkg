#!/usr/bin/env python3
"""Wait for live simulated cliff vectors and OAK obstacles before starting the drive gate."""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy
)
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import UInt8MultiArray


class SimSafetyReady(Node):
    def __init__(self, minimum_messages: int, timeout_s: float) -> None:
        super().__init__("sim_safety_ready")
        self.minimum_messages = int(minimum_messages)
        self.timeout_s = float(timeout_s)
        self.count = 0
        self.oak_count = 0
        self.create_subscription(
            UInt8MultiArray, "/k9/cliff/states", self._on_states, 10
        )
        oak_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            PointCloud2, "/oak/obstacles", self._on_oak, oak_qos
        )

    def _on_states(self, _msg: UInt8MultiArray) -> None:
        self.count += 1

    def _on_oak(self, _msg: PointCloud2) -> None:
        self.oak_count += 1


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = SimSafetyReady(3, 60.0)
        deadline = time.monotonic() + node.timeout_s
        while rclpy.ok() and (
            node.count < node.minimum_messages or node.oak_count < 2
        ):
            if time.monotonic() > deadline:
                node.get_logger().error(
                    "simulated safety inputs were not ready within "
                    f"{node.timeout_s:.1f} s: cliff={node.count} "
                    f"oak={node.oak_count}"
                )
                return 1
            rclpy.spin_once(node, timeout_sec=0.05)
        node.get_logger().info(
            f"simulated safety inputs ready: cliff={node.count} "
            f"oak={node.oak_count}"
        )
        return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
