#!/usr/bin/env python3
"""Check fake_vel_transform.init_spin_speed via rclpy parameter service."""

import argparse
import sys
import time

import rclpy
from rcl_interfaces.srv import GetParameters


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--timeout", type=float, default=25.0)
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("spin_param_check")
    service = f"/{args.namespace}/fake_vel_transform/get_parameters"
    client = node.create_client(GetParameters, service)
    deadline = time.monotonic() + args.timeout

    try:
        while time.monotonic() < deadline and rclpy.ok():
            if client.service_is_ready():
                req = GetParameters.Request()
                req.names = ["init_spin_speed"]
                future = client.call_async(req)
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
                if future.done() and future.result() is not None:
                    values = future.result().values
                    if values:
                        spin = values[0].double_value
                        print(f"init_spin_speed={spin:.3f}")
                        return 0 if abs(spin) < 1e-6 else 2
            rclpy.spin_once(node, timeout_sec=0.2)
        print(f"parameter service not available: {service}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
