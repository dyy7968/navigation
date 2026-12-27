#!/usr/bin/env python3
"""Graphical mouse-driven teleop panel for the RMUC robot.

Publishes geometry_msgs/Twist directly to /<namespace>/cmd_vel, bypassing Nav2.
Use with the manual-only simulation mode (start_manual_only.sh) so cmd_vel is
not contended by Nav2's velocity_smoother.

Frame handling (important):
  The robot_base ChassisController treats incoming cmd_vel.linear.x/y as being
  in the GIMBAL frame and rotates it by cur_yaw_ (gimbal yaw relative to chassis,
  = gimbal_yaw_odom_joint + gimbal_yaw_joint) into the chassis/body frame:
      v_body = R(+cur_yaw_) * v_cmd
  By default this panel lets the user drive in the BODY (car-head) frame, so it
  applies the inverse rotation before publishing:
      v_cmd = R(-cur_yaw_) * v_body_desired
  so pressing forward always moves along the car head, regardless of gimbal angle.
  Use --frame gimbal to disable compensation (drive along gimbal direction).

Controls (mouse only, no terminal needed while driving):
  - Virtual joystick (default mode "全向移动"): where you drag is where the
    car goes. Drag direction = body-frame translation direction (up = forward,
    right = strafe right, diagonal = diagonal strafe), drag distance = speed.
    Release to stop. An alternative "前进+转向" mode keeps the old behavior
    (up/down = forward/back, left/right = turn).
  - Direction buttons: press and hold to move, release to stop.
  - STOP button: instant emergency stop.
"""

import argparse
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState

import tkinter as tk


class DrivePanel:
    def __init__(self, args):
        self.ns = args.namespace.strip("/")
        self.speed = args.speed
        self.turn = args.turn
        self.mode = "omni"           # joystick mode: "omni" (drag direction = move direction) or "turn"
        self.frame = args.frame      # "body" (car head) or "gimbal"
        self.cur_yaw = 0.0           # gimbal yaw relative to chassis (rad)
        self.got_joint = False

        # Velocity contributions (desired in body frame)
        self.held = (0.0, 0.0, 0.0)      # (linear.x, linear.y, angular.z) from buttons
        self.joy = (0.0, 0.0, 0.0)       # from joystick
        self.joy_active = False

        # ROS setup
        rclpy.init(args=None)
        self.node = Node("drive_panel")
        self.pub = self.node.create_publisher(Twist, f"/{self.ns}/cmd_vel", 10)
        self.topic = f"/{self.ns}/cmd_vel"
        self.node.create_subscription(
            JointState, f"/{self.ns}/joint_states", self._joint_cb, 10
        )

        self._build_gui()
        self._publish_zero()
        self._tick()

    def _joint_cb(self, msg):
        """Compute gimbal yaw relative to chassis, matching IgnGimbalEncoder."""
        yaw = 0.0
        found = False
        for name, pos in zip(msg.name, msg.position):
            if name in ("gimbal_yaw_odom_joint", "gimbal_yaw_joint"):
                yaw += pos
                found = True
        if found:
            self.cur_yaw = math.remainder(yaw, 2 * math.pi)
            self.got_joint = True

    # ---------- GUI ----------
    def _build_gui(self):
        self.root = tk.Tk()
        self.root.title("Robot Drive Panel  |  " + self.topic)
        self.root.geometry("660x585")
        self.root.resizable(False, False)
        self.root.configure(bg="#1e1e24")

        title = tk.Label(
            self.root, text="图形化驾驶面板（鼠标操作）",
            fg="#ffffff", bg="#1e1e24", font=("Sans", 15, "bold")
        )
        title.pack(pady=(10, 2))

        sub = tk.Label(
            self.root, text=f"直连 {self.topic}  ·  已绕过 Nav2",
            fg="#9aa0b0", bg="#1e1e24", font=("Sans", 9)
        )
        sub.pack()

        # Status line
        self.status = tk.Label(
            self.root, text="当前速度: x=0.00  y=0.00  yaw=0.00",
            fg="#7ee787", bg="#25252e", font=("Mono", 10),
            padx=10, pady=6, anchor="w"
        )
        self.status.pack(fill="x", padx=14, pady=(10, 6))

        body = tk.Frame(self.root, bg="#1e1e24")
        body.pack(fill="both", expand=True, padx=14)

        # ---- Left: joystick ----
        left = tk.Frame(body, bg="#1e1e24")
        left.pack(side="left", padx=(0, 16))

        tk.Label(left, text="虚拟摇杆（按住拖动，拖向哪就往哪走）", fg="#c9d1d9",
                 bg="#1e1e24", font=("Sans", 10)).pack()

        self.joy_size = 210
        self.cx = self.cy = self.joy_size // 2
        self.joy_r = 88
        self.canvas = tk.Canvas(
            left, width=self.joy_size, height=self.joy_size,
            bg="#2b2b36", highlightthickness=2, highlightbackground="#444455"
        )
        self.canvas.pack(pady=6)
        self._draw_joystick(0, 0)
        self.canvas.bind("<ButtonPress-1>", self._joy_press)
        self.canvas.bind("<B1-Motion>", self._joy_drag)
        self.canvas.bind("<ButtonRelease-1>", self._joy_release)

        mode_row = tk.Frame(left, bg="#1e1e24")
        mode_row.pack(fill="x")
        tk.Label(mode_row, text="摇杆模式:", fg="#9aa0b0",
                 bg="#1e1e24", font=("Sans", 9)).pack(side="left")
        self.mode_var = tk.StringVar(value="omni")
        tk.Radiobutton(mode_row, text="全向移动", variable=self.mode_var, value="omni",
                       command=self._on_mode, fg="#7ee787", bg="#1e1e24",
                       selectcolor="#3a3a48", activebackground="#1e1e24",
                       activeforeground="#ffffff").pack(side="left", padx=4)
        tk.Radiobutton(mode_row, text="前进+转向", variable=self.mode_var, value="turn",
                       command=self._on_mode, fg="#c9d1d9", bg="#1e1e24",
                       selectcolor="#3a3a48", activebackground="#1e1e24",
                       activeforeground="#ffffff").pack(side="left")

        # Frame reference switch
        frame_row = tk.Frame(left, bg="#1e1e24")
        frame_row.pack(fill="x", pady=(6, 0))
        tk.Label(frame_row, text="前进参考:", fg="#9aa0b0",
                 bg="#1e1e24", font=("Sans", 9)).pack(side="left")
        self.frame_var = tk.StringVar(value=self.frame)
        tk.Radiobutton(frame_row, text="车头", variable=self.frame_var, value="body",
                       command=self._on_frame, fg="#7ee787", bg="#1e1e24",
                       selectcolor="#3a3a48", activebackground="#1e1e24",
                       activeforeground="#ffffff").pack(side="left", padx=4)
        tk.Radiobutton(frame_row, text="云台", variable=self.frame_var, value="gimbal",
                       command=self._on_frame, fg="#c9d1d9", bg="#1e1e24",
                       selectcolor="#3a3a48", activebackground="#1e1e24",
                       activeforeground="#ffffff").pack(side="left")

        # ---- Right: buttons + sliders ----
        right = tk.Frame(body, bg="#1e1e24")
        right.pack(side="left", fill="both", expand=True)

        tk.Label(right, text="方向按钮（按住移动，松开即停）", fg="#c9d1d9",
                 bg="#1e1e24", font=("Sans", 10)).pack()

        grid = tk.Frame(right, bg="#1e1e24")
        grid.pack(pady=6)

        self._mk_button(grid, "↖ 左前", 0, 0, (1, 1, 0))
        self._mk_button(grid, "↑ 前进", 0, 1, (1, 0, 0))
        self._mk_button(grid, "↗ 右前", 0, 2, (1, -1, 0))
        self._mk_button(grid, "↶ 左转", 1, 0, (0, 0, 1))
        self._mk_button(grid, "← 左移", 1, 1, (0, 1, 0))
        self._mk_button(grid, "↷ 右转", 1, 2, (0, 0, -1))
        self._mk_button(grid, "↓ 后退", 2, 0, (-1, 0, 0))
        self._mk_button(grid, "→ 右移", 2, 1, (0, -1, 0))
        self._mk_button(grid, "↘ 右后", 2, 2, (-1, -1, 0))

        stop = tk.Button(
            right, text="■  急停 / STOP", bg="#c0392b", fg="#ffffff",
            font=("Sans", 12, "bold"), relief="raised", bd=3,
            activebackground="#e74c3c", command=self._emergency_stop
        )
        stop.pack(fill="x", pady=(10, 6), ipady=6)

        sl = tk.Frame(right, bg="#1e1e24")
        sl.pack(fill="x")
        self.speed_scale = tk.Scale(
            sl, from_=0.1, to=0.8, resolution=0.05, orient="horizontal",
            label="前进速度 (m/s)", fg="#c9d1d9", bg="#1e1e24",
            troughcolor="#3a3a48", highlightbackground="#1e1e24",
            font=("Sans", 8), length=250
        )
        self.speed_scale.set(self.speed)
        self.speed_scale.pack(fill="x", pady=2)
        self.turn_scale = tk.Scale(
            sl, from_=0.2, to=1.2, resolution=0.05, orient="horizontal",
            label="转向速度 (rad/s)", fg="#c9d1d9", bg="#1e1e24",
            troughcolor="#3a3a48", highlightbackground="#1e1e24",
            font=("Sans", 8), length=250
        )
        self.turn_scale.set(self.turn)
        self.turn_scale.pack(fill="x", pady=2)

        hint = tk.Label(
            self.root,
            text="松开鼠标即停 · 摇杆拖向哪就朝哪平移 · 关闭窗口自动停车 · 需先运行 start_manual_only.sh（无 Nav2 抢占）",
            fg="#7d8590", bg="#1e1e24", font=("Sans", 8)
        )
        hint.pack(pady=(6, 8))

        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.bind("<FocusOut>", lambda e: self._release_all())
        self.root.bind("<Escape>", lambda e: self._emergency_stop())

    def _mk_button(self, parent, text, r, c, vec):
        btn = tk.Button(
            parent, text=text, width=8, height=2,
            bg="#3a4a63", fg="#ffffff", font=("Sans", 10, "bold"),
            relief="raised", bd=2, activebackground="#5a7aa8"
        )
        btn.grid(row=r, column=c, padx=3, pady=3)
        btn.bind("<ButtonPress-1>", lambda e, v=vec: self._set_held(v))
        btn.bind("<ButtonRelease-1>", lambda e: self._set_held((0, 0, 0)))
        btn.bind("<Leave>", lambda e: self._set_held((0, 0, 0)))

    def _draw_joystick(self, nx, ny):
        c = self.canvas
        c.delete("all")
        cx, cy, r = self.cx, self.cy, self.joy_r
        c.create_oval(cx - r, cy - r, cx + r, cy + r, fill="#333340", outline="#555568", width=2)
        # 8 direction ticks so the drag direction reads clearly
        for i in range(8):
            ang = math.radians(i * 45)
            x0 = cx + (r - 12) * math.cos(ang)
            y0 = cy - (r - 12) * math.sin(ang)
            x1 = cx + r * math.cos(ang)
            y1 = cy - r * math.sin(ang)
            c.create_line(x0, y0, x1, y1, fill="#5c5c72")
        c.create_text(cx, cy - r + 20, text="前", fill="#8b93a7", font=("Sans", 8))
        kx = cx + nx * r
        ky = cy - ny * r
        c.create_oval(kx - 22, ky - 22, kx + 22, ky + 22,
                      fill="#58a6ff" if self.joy_active else "#6e7681",
                      outline="#ffffff", width=2)

    # ---------- Joystick handlers ----------
    def _joy_update(self, event):
        dx = event.x - self.cx
        dy = self.cy - event.y  # up = positive
        dist = math.hypot(dx, dy)
        if dist > self.joy_r:
            dx = dx * self.joy_r / dist
            dy = dy * self.joy_r / dist
        nx = dx / self.joy_r
        ny = dy / self.joy_r
        self._draw_joystick(nx, ny)
        speed = self.speed_scale.get()
        turn = self.turn_scale.get()
        if self.mode == "omni":
            # drag direction = travel direction in the body frame (omni chassis)
            lx = ny * speed        # up = forward, down = backward
            ly = -nx * speed       # right = strafe right, left = strafe left
            az = 0.0
        else:
            lx = ny * speed        # up/down = forward/backward
            ly = 0.0
            az = -nx * turn        # left/right = turn
        self.joy = (lx, ly, az)
        self.joy_active = True

    def _joy_press(self, event):
        self._joy_update(event)

    def _joy_drag(self, event):
        self._joy_update(event)

    def _joy_release(self, event):
        self.joy = (0.0, 0.0, 0.0)
        self.joy_active = False
        self._draw_joystick(0, 0)

    def _on_mode(self):
        self.mode = self.mode_var.get()
        self.joy = (0.0, 0.0, 0.0)
        self.joy_active = False
        self._draw_joystick(0, 0)

    def _on_frame(self):
        self.frame = self.frame_var.get()
        self._release_all()

    # ---------- Button handlers ----------
    def _set_held(self, vec):
        mx, my, mz = vec
        mag = math.hypot(mx, my)
        if mag > 1.0:  # diagonal buttons: keep resultant speed <= max speed
            mx /= mag
            my /= mag
        speed = self.speed_scale.get()
        turn = self.turn_scale.get()
        self.held = (mx * speed, my * speed, mz * turn)

    def _release_all(self):
        self.held = (0.0, 0.0, 0.0)
        self.joy = (0.0, 0.0, 0.0)
        self.joy_active = False
        self._draw_joystick(0, 0)

    def _emergency_stop(self):
        self._release_all()
        self._publish_zero()

    # ---------- ROS ----------
    def _to_cmd_vel(self, lx, ly, az):
        """Convert desired body-frame velocity into cmd_vel (gimbal frame)."""
        if self.frame == "body" and self.got_joint:
            c, s = math.cos(self.cur_yaw), math.sin(self.cur_yaw)
            # Inverse of ChassisController's v_body = R(+cur_yaw)*v_cmd
            return (c * lx + s * ly, -s * lx + c * ly, az)
        return (lx, ly, az)

    def _publish(self, lx, ly, az):
        msg = Twist()
        msg.linear.x = float(lx)
        msg.linear.y = float(ly)
        msg.angular.z = float(az)
        self.pub.publish(msg)
        yaw_deg = math.degrees(self.cur_yaw) if self.got_joint else 0.0
        status = f"车体指令: x={lx:+.2f} y={ly:+.2f} yaw={az:+.2f}"
        status += f" | 云台偏角={yaw_deg:+.0f}° ({'车头参考' if self.frame == 'body' else '云台参考'})"
        if self.frame == "body" and not self.got_joint:
            status += " [未收到 joint_states]"
        self.status.config(text=status)

    def _publish_zero(self):
        self._publish(0.0, 0.0, 0.0)

    def _tick(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        if self.joy_active:
            lx, ly, az = self.joy
        else:
            lx, ly, az = self.held
        cx, cy, cz = self._to_cmd_vel(lx, ly, az)
        self._publish(cx, cy, cz)
        self.root.after(50, self._tick)  # 20 Hz

    def _on_close(self):
        for _ in range(10):
            self._publish_zero()
        self.node.destroy_node()
        rclpy.shutdown()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    p = argparse.ArgumentParser(description="Mouse-only GUI teleop panel for /<ns>/cmd_vel")
    p.add_argument("--namespace", default="red_standard_robot1")
    p.add_argument("--speed", type=float, default=0.3, help="max linear speed (m/s)")
    p.add_argument("--turn", type=float, default=0.5, help="max angular speed (rad/s)")
    p.add_argument("--frame", choices=["body", "gimbal"], default="body",
                   help="forward reference: body=car head (compensates gimbal), gimbal=raw")
    args = p.parse_args()
    DrivePanel(args).run()


if __name__ == "__main__":
    main()
