#!/usr/bin/env python3
"""Live monitor: error between the robot's actual pose and a target pose.

Position and Nav2 heading are read from map -> gimbal_yaw_fake (the same
frame send_goal.py uses for position_error_m / yaw_error_rad).
The true chassis heading is read from map -> base_footprint (the frame
rotate_in_place.py uses). Heading errors differ when the gimbal is turned.

Usage (in your own terminal, stack running):
  /usr/bin/python3 ~/navigation_task/scripts/error_monitor.py \
      --namespace red_standard_robot1 --x 3.6 --y -4.1 --yaw 0.0
"""

import argparse
import math
import sys
import time

import rclpy
import rclpy.time
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
import tf2_ros
from tf_utils import NamespacedTFListener

POSITION_FRAME = "gimbal_yaw_fake"
HEADING_FRAME = "base_footprint"


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class ErrorMonitor(Node):
    def __init__(self, namespace: str):
        super().__init__(
            "error_monitor",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = NamespacedTFListener(self, self.tf_buffer, namespace)

    def pose(self, source_frame: str):
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", source_frame, rclpy.time.Time(), timeout=Duration(seconds=0.2)
            )
        except Exception:
            return None
        p = tf.transform.translation
        return p.x, p.y, yaw_from_quaternion(tf.transform.rotation)


def main():
    parser = argparse.ArgumentParser(description="Live robot pose vs target error monitor")
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--x", type=float, required=True, help="target x in map (m)")
    parser.add_argument("--y", type=float, required=True, help="target y in map (m)")
    parser.add_argument("--yaw", type=float, default=0.0, help="target yaw in map (rad)")
    parser.add_argument("--rate", type=float, default=5.0, help="print rate Hz")
    parser.add_argument("--duration", type=float, default=0.0, help="stop after N seconds (0 = until Ctrl+C)")
    parser.add_argument("--tolerance-m", type=float, default=0.15, help="position tolerance (m)")
    parser.add_argument("--tolerance-deg", type=float, default=20.0, help="heading tolerance (deg)")
    args = parser.parse_args()

    rclpy.init()
    node = ErrorMonitor(args.namespace)
    period = 1.0 / max(args.rate, 0.5)
    start = time.monotonic()
    waited = False

    print(f"target: x={args.x:.3f} y={args.y:.3f} yaw={args.yaw:.3f} rad ({math.degrees(args.yaw):+.1f} deg) [map]")
    print(f"tolerances: pos {args.tolerance_m} m / heading {args.tolerance_deg} deg")
    print("note: nav_yaw = map->gimbal_yaw_fake (Nav2 frame), car_head = map->base_footprint (true chassis)")
    print("press Ctrl+C to stop")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            p_pos = node.pose(POSITION_FRAME)
            p_head = node.pose(HEADING_FRAME)
            t = time.monotonic() - start

            if p_pos is None:
                if not waited:
                    print("[waiting] map -> gimbal_yaw_fake TF not available yet ...", flush=True)
                    waited = True
            else:
                waited = False
                x, y, yaw_nav = p_pos
                err_pos = math.hypot(x - args.x, y - args.y)
                err_nav = angle_diff(args.yaw, yaw_nav)
                head_txt = ""
                err_head = None
                if p_head is not None:
                    yaw_head = p_head[2]
                    err_head = angle_diff(args.yaw, yaw_head)
                    head_txt = f" | car_head={math.degrees(yaw_head):+6.1f}deg err={math.degrees(err_head):+6.1f}deg"
                check_yaw = err_head if err_head is not None else err_nav
                ok = err_pos <= args.tolerance_m and abs(math.degrees(check_yaw)) <= args.tolerance_deg
                print(
                    f"t={t:6.1f}s pos=({x:+7.3f},{y:+7.3f}) err_pos={err_pos:.3f}m"
                    f" nav_yaw={math.degrees(yaw_nav):+6.1f}deg err={math.degrees(err_nav):+6.1f}deg"
                    f"{head_txt} {'OK' if ok else '--'}",
                    flush=True,
                )

            if args.duration > 0 and t >= args.duration:
                break
            time.sleep(max(0.0, period - 0.05))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass  # already shut down by a signal (e.g. timeout/SIGTERM)


if __name__ == "__main__":
    main()
