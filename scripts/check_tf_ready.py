#!/usr/bin/env python3
"""Wait until a required TF frame is visible on the namespaced TF topics."""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class FrameChecker(Node):
    def __init__(self, namespace: str):
        super().__init__("check_tf_ready")
        self.frames = set()
        ns = namespace.strip("/")
        self.create_subscription(
            TFMessage,
            f"/{ns}/tf",
            lambda msg: self._on_tf(msg),
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE),
        )
        static_qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            TFMessage,
            f"/{ns}/tf_static",
            lambda msg: self._on_tf(msg),
            static_qos,
        )

    def _on_tf(self, msg: TFMessage):
        for transform in msg.transforms:
            self.frames.add(transform.header.frame_id)
            self.frames.add(transform.child_frame_id)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--frame", default="base_footprint")
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()

    rclpy.init()
    node = FrameChecker(args.namespace)
    deadline = time.monotonic() + args.timeout
    found = False
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        if args.frame in node.frames:
            found = True
            break
    if found:
        print(f"TF frame ready: {args.frame} (frames={len(node.frames)})")
    else:
        print(f"TF frame missing: {args.frame} (frames={sorted(node.frames)})")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if found else 1)


if __name__ == "__main__":
    main()
