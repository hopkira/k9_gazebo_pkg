#!/usr/bin/env python3
"""Wait for live simulated cliff vectors before starting the drive gate."""
from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray


class SimSafetyReady(Node):
    def __init__(self, minimum_messages: int, timeout_s: float) -> None:
        super().__init__("sim_safety_ready")
        self.minimum_messages = int(minimum_messages)
        self.timeout_s = float(timeout_s)
        self.count = 0
        self.create_subscription(
            UInt8MultiArray, "/k9/cliff/states", self._on_states, 10
        )

    def _on_states(self, _msg: UInt8MultiArray) -> None:
        self.count += 1


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = SimSafetyReady(3, 30.0)
        deadline = time.monotonic() + node.timeout_s
        while rclpy.ok() and node.count < node.minimum_messages:
            if time.monotonic() > deadline:
                node.get_logger().error(
                    "simulated cliff states were not ready within "
                    f"{node.timeout_s:.1f} s"
                )
                return 1
            rclpy.spin_once(node, timeout_sec=0.05)
        node.get_logger().info(
            f"simulated cliff stream ready ({node.count} messages)"
        )
        return 0 if node.count >= node.minimum_messages else 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
