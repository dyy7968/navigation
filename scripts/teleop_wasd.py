#!/usr/bin/env python3
"""WASD keyboard teleoperation for the RMU standard robot in Gazebo.

Publishes geometry_msgs/Twist directly to /<namespace>/cmd_vel (bypasses Nav2).
Unlike the stock teleop_twist_keyboard, this uses WASD for drive/turn, Q/E for
strafe, adds an idle auto-stop timeout so the robot never runs away into a wall,
and always commands zero velocity on exit.

Keys (press once to keep moving, press another key to change, Space/k to stop):
  W / S : forward / backward      (linear.x)
  A / D : turn left / right       (angular.z, + = CCW, - = CW)
  Q / E : strafe left / right     (linear.y, omnidirectional chassis)
  Space / k : stop (zero velocity)
  + / - : increase / decrease speed by 10%  (also = / _ )
  Ctrl+C : quit and stop

Run in an interactive terminal (needs a TTY):
  ros2 run ... is not used; launch directly with /usr/bin/python3 after sourcing ROS.
"""

import argparse
import os
import select
import sys
import termios
import time
import tty

import math

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState


# (linear.x, linear.y, angular.z) multipliers
MOVE_BINDINGS = {
    'w': (1.0, 0.0, 0.0),   # forward
    's': (-1.0, 0.0, 0.0),  # backward
    'a': (0.0, 0.0, 1.0),   # turn left (CCW, +yaw)
    'd': (0.0, 0.0, -1.0),  # turn right (CW, -yaw)
    'q': (0.0, 1.0, 0.0),   # strafe left (+y)
    'e': (0.0, -1.0, 0.0),  # strafe right (-y)
}

HELP = """\
WASD teleop  (direct /<ns>/cmd_vel, bypasses Nav2)
  W/S : forward / backward
  A/D : turn left / right
  Q/E : strafe left / right (omni)
  Space / k : STOP
  +/- : speed up / down 10%
  Ctrl+C : quit & auto-stop
"""


def get_key(timeout=0.0):
    """Read one key in raw mode (set once before loop); return '' if none."""
    fd = sys.stdin.fileno()
    ready, _, _ = select.select([fd], [], [], timeout)
    if not ready:
        return ''
    return os.read(fd, 1).decode(errors='ignore')


def main():
    parser = argparse.ArgumentParser(description="WASD keyboard teleop (cmd_vel).")
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--speed", type=float, default=0.3, help="linear speed m/s")
    parser.add_argument("--turn", type=float, default=0.5, help="angular speed rad/s")
    parser.add_argument("--idle-stop", type=float, default=3.0,
                        help="auto zero velocity after N seconds without a key (0=disable)")
    parser.add_argument("--rate", type=float, default=20.0, help="publish rate Hz")
    parser.add_argument("--frame", choices=["body", "gimbal"], default="body",
                        help="forward reference: body=car head (compensates gimbal), gimbal=raw")
    args = parser.parse_args()

    if not sys.stdin.isatty():
        print("[ERROR] must run in an interactive terminal (TTY).", file=sys.stderr)
        sys.exit(1)

    settings = termios.tcgetattr(sys.stdin)
    tty.setraw(sys.stdin.fileno())
    rclpy.init()
    node = rclpy.create_node("teleop_wasd")
    ns = args.namespace.strip("/")
    pub = node.create_publisher(Twist, f"/{ns}/cmd_vel", 10)

    # Gimbal yaw relative to chassis (matches ChassisController's cur_yaw_).
    state = {"yaw": 0.0, "ready": False}

    def joint_cb(msg):
        yaw = 0.0
        found = False
        for name, pos in zip(msg.name, msg.position):
            if name in ("gimbal_yaw_odom_joint", "gimbal_yaw_joint"):
                yaw += pos
                found = True
        if found:
            state["yaw"] = math.remainder(yaw, 2 * math.pi)
            state["ready"] = True

    node.create_subscription(JointState, f"/{ns}/joint_states", joint_cb, 10)

    speed, turn = args.speed, args.turn
    mx = my = mz = 0.0
    last_key = time.monotonic()
    period = 1.0 / max(args.rate, 1.0)

    def publish(x, y, th):
        # x, y, th are multipliers; convert to body-frame velocity first.
        bx, by = x * speed, y * speed
        if args.frame == "body" and state["ready"]:
            # ChassisController does v_body = R(+yaw) * v_cmd, so invert it.
            c, s = math.cos(state["yaw"]), math.sin(state["yaw"])
            lx = c * bx + s * by
            ly = -s * bx + c * by
        else:
            lx, ly = bx, by
        msg = Twist()
        msg.linear.x = lx
        msg.linear.y = ly
        msg.angular.z = th * turn
        pub.publish(msg)

    try:
        print(HELP)
        print(f"topic=/{ns}/cmd_vel  speed={speed:.2f} m/s  turn={turn:.2f} rad/s")
        print(f"idle auto-stop = {args.idle_stop:.1f}s (press Space/k to stop now)")
        print(f"forward reference = {args.frame} ({'沿车头方向，已补偿云台角' if args.frame == 'body' else '沿云台方向'})")
        while rclpy.ok():
            key = get_key(timeout=period)
            if key:
                last_key = time.monotonic()
                kl = key.lower()
                if kl in MOVE_BINDINGS:
                    mx, my, mz = MOVE_BINDINGS[kl]
                    print(f"[{kl.upper()}] cmd_vel -> linear=({mx*speed:.2f},{my*speed:.2f}) "
                          f"angular.z={mz*turn:.2f}", flush=True)
                elif key in (' ', 'k', '\x03'):
                    if key == '\x03':  # Ctrl+C
                        break
                    mx = my = mz = 0.0
                    print("[STOP] cmd_vel -> 0", flush=True)
                elif key in ('+', '='):
                    speed *= 1.1
                    turn *= 1.1
                    print(f"faster: speed={speed:.2f} m/s  turn={turn:.2f} rad/s")
                elif key in ('-', '_'):
                    speed *= 0.9
                    turn *= 0.9
                    print(f"slower: speed={speed:.2f} m/s  turn={turn:.2f} rad/s")
            # Idle auto-stop: never let the robot run away if the user forgot to stop.
            if args.idle_stop > 0 and (mx or my or mz) and \
                    time.monotonic() - last_key > args.idle_stop:
                mx = my = mz = 0.0
                print("idle timeout -> auto stop")
            publish(mx, my, mz)
            rclpy.spin_once(node, timeout_sec=0.0)
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
    finally:
        # Always send several zero-velocity commands so the chassis really stops.
        for _ in range(10):
            publish(0.0, 0.0, 0.0)
            time.sleep(0.02)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()
        print("\nstopped.")


if __name__ == "__main__":
    main()
