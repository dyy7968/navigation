#!/usr/bin/env python3
"""Rotate the robot in place to a target heading using closed-loop cmd_vel.

The Nav2 NavigateToPose goal is consumed by OmniPidPursuitController and uses the
"gimbal_yaw_fake" frame (which cancels the chassis heading), so reaching a
position goal does not guarantee the chassis heading turns. This script directly
commands /<namespace>/cmd_vel angular.z and closes the loop on the real chassis
heading from <target_frame> -> base_footprint TF until the desired yaw is met.

Examples:
  # Turn 45 deg to the robot's right (clockwise, negative yaw)
  rotate_in_place.py --delta-deg -45 --output ...
  # Face absolute map yaw = -0.785 rad
  rotate_in_place.py --yaw-deg -45 --output ...
"""

import argparse
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
import tf2_ros
from tf_utils import NamespacedTFListener


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class InPlaceRotator(Node):
    def __init__(self, namespace: str):
        super().__init__("in_place_rotator")
        ns = namespace.strip("/")
        self.cmd_pub = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = NamespacedTFListener(self, self.tf_buffer, namespace)

    def current_yaw(self, target_frame: str, source_frame: str):
        try:
            tf = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
            return yaw_from_quaternion(tf.transform.rotation)
        except Exception:
            return None

    def publish(self, angular_z: float):
        msg = Twist()
        msg.angular.z = angular_z
        self.cmd_pub.publish(msg)

    def run(
        self,
        target_frame: str,
        source_frame: str,
        yaw_deg,
        delta_deg,
        max_angular: float,
        kp: float,
        tolerance_deg: float,
        timeout: float,
    ) -> dict:
        # Wait until chassis heading TF is available
        start_yaw = None
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            start_yaw = self.current_yaw(target_frame, source_frame)
            if start_yaw is not None:
                break
        if start_yaw is None:
            return {
                "result": "TF_UNAVAILABLE",
                "frames": [target_frame, source_frame],
                "start_yaw_deg": None,
                "target_yaw_deg": None,
                "stop_yaw_deg": None,
                "yaw_error_deg": None,
                "elapsed_s": 0.0,
            }

        if delta_deg is not None:
            target_yaw = start_yaw + math.radians(delta_deg)
        else:
            target_yaw = math.radians(yaw_deg)

        tol = math.radians(tolerance_deg)
        start = time.monotonic()
        last_yaw = start_yaw
        result = "TIMEOUT"

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            cur = self.current_yaw(target_frame, source_frame)
            if cur is None:
                continue
            last_yaw = cur
            err = angle_diff(target_yaw, cur)
            if abs(err) <= tol:
                result = "SUCCEEDED"
                break
            if time.monotonic() - start > timeout:
                result = "TIMEOUT"
                break
            omega = max(-max_angular, min(max_angular, kp * err))
            self.publish(omega)

        # Always command zero velocity to stop cleanly
        for _ in range(10):
            self.publish(0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

        elapsed = time.monotonic() - start
        return {
            "result": result,
            "mode": "delta" if delta_deg is not None else "absolute",
            "frames": [target_frame, source_frame],
            "start_yaw_deg": round(math.degrees(start_yaw), 3),
            "target_yaw_deg": round(math.degrees(target_yaw), 3),
            "stop_yaw_deg": round(math.degrees(last_yaw), 3),
            "yaw_error_deg": round(math.degrees(angle_diff(target_yaw, last_yaw)), 3),
            "elapsed_s": round(elapsed, 3),
        }


def main():
    parser = argparse.ArgumentParser(
        description="Rotate the robot chassis in place to a target yaw (closed loop)."
    )
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--target-frame", default="map")
    parser.add_argument("--source-frame", default="base_footprint")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--delta-deg",
        type=float,
        help="Relative turn in degrees: negative = right/clockwise, positive = left.",
    )
    group.add_argument(
        "--yaw-deg",
        type=float,
        help="Absolute target heading in degrees in the target frame.",
    )
    parser.add_argument("--max-angular", type=float, default=0.6, help="Max |angular.z| rad/s")
    parser.add_argument("--kp", type=float, default=2.0, help="Proportional gain")
    parser.add_argument("--tolerance-deg", type=float, default=3.0)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    rclpy.init()
    rotator = InPlaceRotator(args.namespace)
    record = rotator.run(
        args.target_frame,
        args.source_frame,
        args.yaw_deg,
        args.delta_deg,
        args.max_angular,
        args.kp,
        args.tolerance_deg,
        args.timeout,
    )
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as handle:
        json.dump(record, handle, ensure_ascii=False, indent=2)
    print(json.dumps(record, ensure_ascii=False, indent=2))
    rotator.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
