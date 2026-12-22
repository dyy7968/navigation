#!/usr/bin/env python3
"""Check that Gazebo simulation clock (/clock) is advancing."""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class ClockChecker(Node):
    def __init__(self):
        super().__init__("check_sim_clock")
        self.last = None
        self.advanced = False
        self.create_subscription(Clock, "/clock", self._cb, 10)

    def _cb(self, msg: Clock):
        stamp = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.last is not None and stamp > self.last:
            self.advanced = True
        self.last = stamp


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    rclpy.init()
    node = ClockChecker()
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline and rclpy.ok() and not node.advanced:
        rclpy.spin_once(node, timeout_sec=0.1)
    ok = node.advanced
    print(f"sim clock {'advancing' if ok else 'NOT advancing'} (last={node.last})")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
