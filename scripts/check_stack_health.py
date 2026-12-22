#!/usr/bin/env python3
"""One-shot health probe for the simulation + Nav2 stack.

Returns 0 when the stack is healthy:
  - /clock is advancing (ROS bridge alive)
  - cloud_registered is being published (point_lio localization alive)
  - fake_vel_transform init_spin_speed == 0.0 (nav container alive)
"""

import argparse
import sys
import time

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--window", type=float, default=5.0)
    parser.add_argument("--clock-only", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    node = Node("stack_health_check")
    counts = {"clock": 0, "cloud": 0}

    node.create_subscription(
        Clock, "/clock", lambda _m: counts.__setitem__("clock", counts["clock"] + 1), 10
    )
    node.create_subscription(
        PointCloud2,
        f"/{args.namespace}/cloud_registered",
        lambda _m: counts.__setitem__("cloud", counts["cloud"] + 1),
        qos_profile_sensor_data,
    )
    param_service = f"/{args.namespace}/fake_vel_transform/get_parameters"
    param_client = node.create_client(GetParameters, param_service)

    end = time.monotonic() + args.window
    while time.monotonic() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    spin_ok = None
    if not args.clock_only:
        if param_client.service_is_ready():
            req = GetParameters.Request()
            req.names = ["init_spin_speed"]
            future = param_client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
            if future.done() and future.result() is not None and future.result().values:
                spin_ok = future.result().values[0].double_value
        else:
            rclpy.spin_once(node, timeout_sec=1.0)
            if param_client.service_is_ready():
                req = GetParameters.Request()
                req.names = ["init_spin_speed"]
                future = param_client.call_async(req)
                rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
                if future.done() and future.result() is not None and future.result().values:
                    spin_ok = future.result().values[0].double_value

    node.destroy_node()
    rclpy.shutdown()

    problems = []
    if counts["clock"] == 0:
        problems.append("no /clock")
    if not args.clock_only and counts["cloud"] == 0:
        problems.append("no cloud_registered")
    if not args.clock_only:
        if spin_ok is None:
            problems.append("no fake_vel_transform param service")
        elif abs(spin_ok) > 1e-6:
            problems.append(f"init_spin_speed={spin_ok}")

    summary = (
        f"clock={counts['clock']} cloud={counts['cloud']} "
        f"spin={'?' if spin_ok is None else f'{spin_ok:.3f}'}"
    )
    if problems:
        print(f"{summary} | " + ", ".join(problems))
        return 1
    print(summary + " | OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
