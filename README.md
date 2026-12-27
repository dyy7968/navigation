# 仿真导航任务（SMBU 原仿真地图）

本仓库对应 `git-alphabet/tasks` 的 `navigation/navigation.md`：任务一单点导航、任务二停发非核心 TF、任务三路点导航。三项任务均已在当前环境完成并留有运行记录，另附键盘/图形化直接驾驶工具（可选扩展，不改变三项任务的导航链路）。

> **路径约定**：下文命令中的 `~/navigation_task` 指本仓库根目录。克隆到其它位置时，将其替换为实际仓库路径即可（例如 `~/navigation`）；`~/ros_ws` 为 ROS 2 工作区，需按第 1 节恢复上游源码与依赖。

## 1. 环境与版本

| 项目 | 版本 / 值 |
| --- | --- |
| OS | Ubuntu 22.04.5 LTS (jammy) |
| ROS 2 | Humble (`ros-humble-ros-base 0.10.0-1jammy`) |
| Nav2 | `ros-humble-navigation2 1.1.20-1jammy`，`ros-humble-nav2-bringup 1.1.20-1jammy` |
| 仿真 | Ignition Fortress 1.0.3，`ros-humble-ros-gz-bridge 0.244.27-1jammy` |
| 上游提交 | `pb2025_sentry_nav@9690352`、`rmu_gazebo_simulator@fa5d810`、`pb2025_robot_description@a0541dd`、`rmoss_core@8209ec5`、`rmoss_gazebo@7443ff0` |

工作区：`~/ros_ws`（`colcon build --symlink-install`）。本任务目录：`~/navigation_task`。

当前机器没有 GPU（无 `/dev/dri`），因此对仿真传感器采样率、相机参数和控制速度做了面向软件渲染的适配；所有运行记录均在同一套最终配置下复跑得到。上游全量 GPU 配置备份在 `/tmp/simulation_robot.sdf.xmacro.gpu`、`/tmp/nav2_params.yaml.gpu`（临时文件，可重新从上游仓库恢复）。

### 相对上游的改动

1. 新增 `config/task_config.yaml`（来自 `/mnt/hgfs/navigation_task`），集中写明地图、初始位姿、坐标系、容差、超时、路点及 TF 停发清单。
2. 新增任务脚本：`send_goal.py`、`follow_waypoints.py`、`export_tf.py`、`diagnose_topics.py`、`wait_for_localization.py`、`tf_utils.py` 及会话脚本 `run_task1_session.sh`、`run_task1_before_tf.sh`、`run_task2_after_tf.sh`、`run_task3_session.sh`。不改动上游定位/规划/控制模块代码。
3. 仿真配置适配（仅参数与模型描述，不替换导航模块）：
   - `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro`：
     - rplidar：`update_rate="1" samples="90" visualize="false"`（上游 10 Hz / 400）；
     - livox：`update_rate="5" samples="375"`（上游 20 Hz / 1875）；
     - 任务一/修改前 TF 树：工业相机启用为 `2 Hz / 640×360`（上游 30 Hz / 1920×1080）；
     - 任务二/修改后 TF 树：注释掉 `industrial_camera` 的 `xmacro_block`，停发相机两条静态 TF。仓库当前在 `pb2025_robot_description` 中保留的最终状态为已停发相机版本，修改前后快照及补丁见 `tf/`。
   - `pb2025_nav_bringup/config/simulation/nav2_params.yaml`：
     - `ign_sim_pointcloud_tool.horizon_scan: 375`（与 livox 375 对齐）；
     - `general_goal_checker.yaw_goal_tolerance: 0.35`（与任务配置一致；上游为 6.28）；
     - `FollowPath.v_linear_max: 0.5`、`min_approach_linear_velocity: 0.15`（上游 2.5 / 0.5，降低惯性滑行以保证停止点在 0.15 m 容差内）；
     - `small_gicp_relocalization.max_dist_sq: 3.0`（上游值，未改）。
   - 官方先验点云 `pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd` 已从上游镜像 `ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2` 构建层提取（3,787,687 点，121,206,237 字节，SHA-256 `5e1bda92eacc6bc338b278a7032dfa49cc1a8eb1d1fee83d09d1d726750d717d`）。
   - `rmu_gazebo_simulator/.../simple_competition_1v1.py` 补 `#!/usr/bin/env python3` 与可执行权限（上游脚本缺 shebang 的修复）。
   - 额外克隆 `gezp/xmacro` 到 `~/ros_ws/src/xmacro`，启动时加入 `PYTHONPATH`。

## 2. 配置原文

`config/task_config.yaml`：

```yaml
simulation:
  world: rmuc_2025
  map_yaml: rmuc_2025.yaml
  map_resolution: 0.05
  map_origin: [-3.58, -9.44, 0.0]
  occupied_thresh: 0.65
  free_thresh: 0.25
  spawn_pose:
    x: 3.4
    y: 9.5
    z: 0.28
    yaw: 0.0
  localization_init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

namespace: red_standard_robot1

frames:
  goal_frame: map
  robot_base_frame: gimbal_yaw_fake
  odom_frame: odom
  lidar_frame: front_mid360

tolerance:
  xy_goal_tolerance_m: 0.15
  yaw_goal_tolerance_rad: 0.35

timeout:
  single_goal_timeout_s: 60.0

task1:
  goal: {x: 5.0, y: 0.0, yaw: 0.0}

task3:
  waypoint_pause_ms: 200
  stop_on_failure: true
  waypoints:
    - {x: 1.5, y: 0.0, yaw: 0.0}
    - {x: 5.0, y: 0.0, yaw: 0.0}
    - {x: 5.0, y: -2.0, yaw: 0.0}
    - {x: 2.0, y: -2.0, yaw: 0.0}

tf_pruning:
  stopped_transforms:
    - {parent: gimbal_pitch, child: front_industrial_camera}
    - {parent: front_industrial_camera, child: front_industrial_camera_optical_frame}
  reason: "Nav2 只使用 front_mid360 作为障碍物/定位传感器，不使用 industrial_camera"
```

上游地图 `pb2025_nav_bringup/map/simulation/rmuc_2025.yaml`：

```yaml
image: rmuc_2025.pgm
mode: trinary
resolution: 0.05
origin: [-3.58, -9.44, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

目标点 `(5.0, 0.0)` 与四个路点 `(1.5, 0) (5, 0) (5, -2) (2, -2)` 在 `rmuc_2025.pgm` 上均为自由栅格（值 254，res=0.05）。

## 3. 启动与运行命令

同一终端会话内启动仿真、导航与客户端（避免跨会话 DDS 收不到数据）：

```bash
export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export PYTHONPATH=/home/dai/ros_ws/src/xmacro:/home/dai/ros_ws/src/sdformat_tools:$PYTHONPATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

ros2 launch rmu_gazebo_simulator bringup_sim.launch.py &
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False &
```

### 任务一（单点导航）

目标点 `map` 系 `(5.0, 0.0, yaw 0.0)`，60 s 超时：

```bash
/usr/bin/python3 ~/navigation_task/scripts/send_goal.py \
  --namespace red_standard_robot1 \
  --x 5.0 --y 0.0 --yaw 0.0 \
  --timeout 60.0 \
  --output ~/navigation_task/records/task1_run1.json
```

一键脚本（含启动、解暂停、等待定位、诊断、发目标）：

- `scripts/run_task1_session.sh`：任务一单点导航，适合当前已停发相机 TF 的最终配置。
- `scripts/run_task1_before_tf.sh`：修改前 TF 树（需相机启用）下导出 `tf/before.txt` 并记录任务一。

若要复现相机启用状态，可将 `tf/simulation_robot.before.sdf.xmacro` 拷回
`~/ros_ws/src/pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro`
后执行 `colcon build --symlink-install --packages-select pb2025_robot_description`。

### 任务二（停发非核心 TF）

保持最终配置（`tf/simulation_robot.after.sdf.xmacro`，即相机 `xmacro_block` 注释状态），执行：

```bash
~/navigation_task/scripts/run_task2_after_tf.sh
```

该脚本会导出 `tf/after.txt`、执行定位诊断，并以同一目标点重跑：

```bash
/usr/bin/python3 ~/navigation_task/scripts/send_goal.py \
  --namespace red_standard_robot1 \
  --x 5.0 --y 0.0 --yaw 0.0 \
  --timeout 60.0 \
  --output ~/navigation_task/records/task2_run1.json
```

### 任务三（路点导航）

使用上游 Nav2 `waypoint_follower` 的 `/red_standard_robot1/follow_waypoints` action（`pb2025_nav_bringup` 的 `navigation_launch.py` 已启动 `waypoint_follower`）：

```bash
/usr/bin/python3 ~/navigation_task/scripts/follow_waypoints.py \
  --namespace red_standard_robot1 --timeout 60.0 \
  --waypoints 1.5 0.0 0.0 5.0 0.0 0.0 5.0 -2.0 0.0 2.0 -2.0 0.0 \
  --output ~/navigation_task/records/task3_run1.json
```

一键脚本：`scripts/run_task3_session.sh`（启动仿真+导航、等待定位、诊断、发送 4 个路点）。
若某个路点超时或动作中止，客户端会取消目标、向 `/cmd_vel` 发布零速度使机器人停在失败位置，并在记录中标记 `failure_index` 与 `route_result: PARTIAL`。

## 4. 任务一运行记录与样例

样例输入（`map` 系）：

```text
x = 5.0, y = 0.0, yaw = 0.0, frame = map, timeout = 60.0 s
```

本次实测输出（`records/task1_run1.json`）：

```json
{
  "target_xyyaw": [5.0, 0.0, 0.0],
  "goal_frame": "map",
  "measured_frame": "gimbal_yaw_fake",
  "stop_pose": [4.87621012236515, -0.0012641036638144434, 0.009164845528792721],
  "position_error_m": 0.1238,
  "yaw_error_rad": 0.0092,
  "elapsed_s": 15.863,
  "result": "SUCCEEDED"
}
```

导航日志：

```text
[bt_navigator]: Begin navigating from current location (0.01, -0.02) to (5.00, 0.00)
[controller_server]: Reached the goal!
[bt_navigator]: Goal succeeded
```

定位链路诊断（10 s 窗口，相机启用状态，官方 PCD 加载 3,787,687 点）：

```text
/clock: 5877
/red_standard_robot1/livox/lidar: 39
/red_standard_robot1/velodyne_points: 39
/red_standard_robot1/livox/imu: 1525
/red_standard_robot1/cloud_registered: 38
/red_standard_robot1/registered_scan: 32
/red_standard_robot1/odometry: 32
/red_standard_robot1/lidar_odometry: 258
clock sim time: 25.755 -> 33.354
```

## 5. 任务二运行结果

- 修改前 TF 树：`tf/before.txt`（26 条边，包含相机两条静态变换）；
- 修改后 TF 树：`tf/after.txt`（24 条边）；
- 停发清单与依据：`tf/stop_list.md`；
- 修改补丁：`tf/stop_camera_tf.patch`；
- 前后模型快照：`tf/simulation_robot.before.sdf.xmacro`、`tf/simulation_robot.after.sdf.xmacro`。

`diff -u tf/before.txt tf/after.txt` 仅删除：

```text
gimbal_pitch -> front_industrial_camera static
front_industrial_camera -> front_industrial_camera_optical_frame static
```

复跑记录（`records/task2_run1.json`）：

```json
{
  "target_xyyaw": [5.0, 0.0, 0.0],
  "goal_frame": "map",
  "measured_frame": "gimbal_yaw_fake",
  "stop_pose": [4.887851282533698, 0.0024542844840152907, 0.0052795468066041615],
  "position_error_m": 0.1122,
  "yaw_error_rad": 0.0053,
  "elapsed_s": 14.708,
  "result": "SUCCEEDED"
}
```

## 6. 任务三运行结果

路点调用方式见第 3 节。运行记录 `records/task3_run1.json`：

| 序号 | 目标 (x, y, yaw) | 结果 | 位置误差 (m) | 朝向误差 (rad) | 耗时 (s) |
| --- | --- | --- | --- | --- | --- |
| 0 | (1.5, 0.0, 0.0) | SUCCEEDED | 0.1321 | 0.0101 | 6.609 |
| 1 | (5.0, 0.0, 0.0) | SUCCEEDED | 0.0830 | 0.0098 | 13.052 |
| 2 | (5.0, -2.0, 0.0) | SUCCEEDED | 0.1219 | 0.0080 | 10.924 |
| 3 | (2.0, -2.0, 0.0) | SUCCEEDED | 0.0945 | 0.0114 | 19.024 |

整条路线：`route_result: COMPLETED`，`failure_index: null`，总耗时 `49.613 s`。全部路点位置误差 ≤ 0.15 m、朝向误差 ≤ 0.35 rad，按顺序完成且途中经过两次转弯。

## 7. 样例输入与预期输出

| 任务 | 样例输入 | 预期输出 |
| --- | --- | --- |
| 任务一 | `map` 系目标 `(5.0, 0.0, 0.0)`，超时 60 s | 动作 `SUCCEEDED`；最终位置误差 ≤ 0.15 m，朝向误差 ≤ 0.35 rad，耗时 ≤ 60 s；记录含 stop_pose/position_error_m/yaw_error_rad/elapsed_s/result |
| 任务二 | 同样目标 `(5.0, 0.0, 0.0)`，相机两条静态 TF 停发后重跑 | TF 树比修改前仅少 2 条相机边；动作 `SUCCEEDED`，误差与耗时在任务一同一容差/超时内 |
| 任务三 | 路点顺序 `(1.5,0,0) → (5,0,0) → (5,-2,0) → (2,-2,0)`，单点超时 60 s | 依次 4 个 `SUCCEEDED`，`route_result: COMPLETED`，每点记录误差/耗时；若某点失败/超时则 `PARTIAL`、给出 `failure_index` 并在失败位置停住 |

## 8. 目录结构

```text
.
├── README.md
├── .gitignore
├── config/
│   ├── task_config.yaml          # 共用仿真配置（地图/初始位姿/坐标系/容差/超时/路点/TF 停发）
│   └── upstream_changes.patch    # 相对上游的全部改动（可 patch -p1 复现）
├── records/
│   ├── task1_run1.json           # 任务一运行记录（SUCCEEDED）
│   ├── task2_run1.json           # 任务二运行记录（SUCCEEDED）
│   ├── task3_run1.json           # 任务三路点记录（4/4 SUCCEEDED）
│   ├── task_new_run1.json        # 附加练习：新单点导航记录
│   ├── task_turn45.json          # 附加练习：右前 45° 导航记录
│   └── rotate_right45.json       # 附加练习：原地旋转记录
├── scripts/
│   ├── send_goal.py              # 任务一/二单点导航客户端
│   ├── follow_waypoints.py       # 任务三路点导航客户端
│   ├── export_tf.py              # TF 树导出（含 tf_static TRANSIENT_LOCAL QoS）
│   ├── diagnose_topics.py        # 定位链路诊断
│   ├── wait_for_localization.py  # 等待定位收敛
│   ├── tf_utils.py               # 命名空间 TF 监听工具
│   ├── rotate_in_place.py        # 原地转车头（闭环 cmd_vel.angular.z）
│   ├── teleop_wasd.py            # WASD 键盘直接驾驶
│   ├── drive_panel.py            # 图形化鼠标驾驶面板（tkinter，含车头方向补偿）
│   ├── drive_panel.desktop       # 桌面启动图标模板
│   ├── launch_drive_panel.sh     # 桌面图标启动脚本
│   ├── start_manual_only.sh      # 仅仿真模式（停 Nav2，释放 cmd_vel）
│   ├── start_task_new_stack.sh   # 一键启动仿真+Nav2（--rviz / --stop）
│   ├── status_task_new_stack.sh  # 栈健康状态
│   ├── watch_task_new_stack.sh   # 看门狗（卡住自动重启）
│   ├── check_*.py                # 时钟 / TF / 自转参数 / 健康检查
│   ├── run_task1_session.sh
│   ├── run_task1_before_tf.sh
│   ├── run_task2_after_tf.sh
│   └── run_task3_session.sh
└── tf/
    ├── before.txt                # 修改前 TF 树（26 条边）
    ├── after.txt                 # 修改后 TF 树（24 条边）
    ├── stop_list.md              # 停发清单、依据、导航各模块坐标系说明
    ├── stop_camera_tf.patch      # 停发相机 TF 的模型补丁
    ├── simulation_robot.before.sdf.xmacro
    └── simulation_robot.after.sdf.xmacro
```

## 与 `navigation/navigation.md` 要求的逐条对照

| 要求 | 对应交付 |
| --- | --- |
| 三次任务共用一套仿真配置，写明地图、初始位姿、目标点坐标系、到达容差、单点超时 | `config/task_config.yaml`，README 第 2 节 |
| 任务一：单点导航，空旷目标点，记录目标/停止位姿/位置误差/朝向误差/耗时/结果 | `scripts/send_goal.py`、`records/task1_run1.json`，README 第 4 节 |
| 任务二：导出修改前 TF 树、标出导航实际查询变换、注明各模块坐标系 | `tf/before.txt`、`tf/stop_list.md`（含定位输出/代价地图/规划器/控制器坐标系表） |
| 任务二：修改前后 TF 树一并提交，逐条说明停发变换及依据 | `tf/before.txt`、`tf/after.txt`、`tf/stop_list.md`、`tf/stop_camera_tf.patch` |
| 任务二：同一目标点再次导航，沿用到达判据与误差记录 | `records/task2_run1.json`（目标同任务一） |
| 任务三：补完路点导航、≥4 路点、首点靠近起点、途中转弯、同坐标系、README 写明调用方式 | `scripts/follow_waypoints.py`、README 第 3/6 节、`records/task3_run1.json` |
| 任务三：失败/超时则停在失败位置并结束 | `follow_waypoints.py` 的 `stop_on_failure`（取消目标 + 零速停车 + `PARTIAL`/`failure_index`） |
| 交付 1：Ubuntu/ROS 2/Nav2 版本与上游改动范围 | README 第 1 节、`config/upstream_changes.patch` |
| 交付 2：仿真启动命令与三项任务运行命令 | README 第 3 节 |
| 交付 3：配置原文（地图/初始位姿/坐标系/容差/超时） | README 第 2 节 |
| 交付 4：任务一目标点与运行记录 | README 第 4 节、`records/task1_run1.json` |
| 交付 5：任务二前后 TF 树与停发清单 | `tf/`，README 第 5 节 |
| 交付 6：样例输入与预期输出 | README 第 7 节 |
| 验收：容差/超时、可复现 | 见第 9 节「验收核对」 |

## 9. 验收核对

- **任务一**：目标 `map (5.0, 0.0, yaw 0.0)`，结果 `SUCCEEDED`，位置误差 `0.1238 m ≤ 0.15`、朝向误差 `0.0092 rad ≤ 0.35`、耗时 `15.863 s ≤ 60`。
- **任务二**：`tf/after.txt` 相对 `tf/before.txt` 仅删除 `tf/stop_list.md` 所列 2 条相机静态边；同目标复跑 `SUCCEEDED`，位置误差 `0.1122 m`、朝向误差 `0.0053 rad`、耗时 `14.708 s`。
- **任务三**：使用上游 Nav2 `waypoint_follower` 的 `/follow_waypoints`，4 个路点按序全部 `SUCCEEDED`，`route_result: COMPLETED`，总耗时 `49.613 s`。
- **可复现性**：三次任务共用 `config/task_config.yaml` 指定的 `map` 目标系、`0.15 m / 0.35 rad` 容差与 `60 s` 单点超时；相对上游的全部源码改动见 `config/upstream_changes.patch`，按第 1 节恢复工作区后重新运行即可复现记录中的结果（允许底盘控制带来的小幅波动）。

## 自动看门狗（可选）
- 启动：`systemd-run --user --wait --collect /bin/bash -c 'exec /home/dai/navigation_task/scripts/watch_task_new_stack.sh'`
- 或前台运行：`~/navigation_task/scripts/watch_task_new_stack.sh`
- 停止：`touch /tmp/task_watchdog.stop`
- 日志：`/tmp/task_watchdog.log`、`/tmp/task_watchdog_stack.log`，当前健康快照：`/tmp/task_watchdog_health.log`
- 行为：每 8 秒探测 `/clock`、`cloud_registered` 和 `fake_vel_transform.init_spin_speed`；连续 2 次异常则 `--stop` 后自动重启整套仿真+导航并等待定位与 Nav2 生命周期激活。

## 软件渲染低速适配（2026-12-23）
- 现象：VMware 软件渲染（`LIBGL_ALWAYS_SOFTWARE=1`，4 核 CPU）下 RViz + Gazebo + Nav2 同跑，load 达 12+，控制器反复 `Failed to make progress`，GUI 2D Goal Pose 表现为小车原地不动。
- 对策：`pb2025_nav_bringup/config/simulation/nav2_params.yaml` 的 `progress_checker` 放宽为 `required_movement_radius: 0.15`（原 0.5）、`movement_time_allowance: 20.0`（原 10.0），降低低速下误判 abort 的概率。install 为软链，改 src 即生效，无需重新编译。
- 还原：把两行改回 `0.5` / `10.0` 即可。
- 推荐用法：`start_task_new_stack.sh --rviz` 启动；GUI 点选目标避开障碍/墙体，选通道中央；若仍卡，先 `pkill -x rviz2` 降负载并用 `send_goal.py` 发目标。

## 原地旋转脚本（2026-12-23）
- `scripts/rotate_in_place.py`：闭环控制 `/<namespace>/cmd_vel` 的 `angular.z`，按 `map -> base_footprint` 真实车头朝向闭环转到目标角度后停稳。
- 背景：Nav2 用 `OmniPidPursuitController` 且 `robot_base_frame=gimbal_yaw_fake`（伪朝前帧），`NavigateToPose` 到位只保证位置，不保证车头转向；要精确转车头需此脚本。
- 用法：右转 45°（顺时针、负 yaw）用 `--delta-deg -45`；转到 map 系绝对朝向用 `--yaw-deg -45`。示例：
  ```bash
  /usr/bin/python3 ~/navigation_task/scripts/rotate_in_place.py \
    --namespace red_standard_robot1 --delta-deg -45 \
    --output ~/navigation_task/records/rotate_right45.json
  ```
- 主要参数：`--delta-deg` / `--yaw-deg`（二选一，度）、`--max-angular`（默认 0.6 rad/s）、`--kp`（2.0）、`--tolerance-deg`（3.0）、`--timeout`（30 s）、`--target-frame`/`--source-frame`（默认 `map`/`base_footprint`）。

## WASD 键盘直接驾驶脚本（2026-12-23）
- `scripts/teleop_wasd.py`：替代原版 `teleop_twist_keyboard`（其键位硬编码无法配置），直接发布 `/<namespace>/cmd_vel` 绕过 Nav2。
- 键位：`W/S` 前进/后退、`A/D` 左转/右转、`Q/E` 左右横移、`Space`/`k` 停车、`+`/`-` 调速、`Ctrl+C` 退出。按一次保持移动，需手动停车。
- 安全保护：`--idle-stop`（默认 3 s）无按键自动归零停车，退出时连发零速，避免底盘无超时保护而一直撞墙。
- 用法（需交互式终端，先 source ROS，且确保 Nav2 未占用 `cmd_vel`）：
  ```bash
  source /opt/ros/humble/setup.bash
  /usr/bin/python3 ~/navigation_task/scripts/teleop_wasd.py \
    --namespace red_standard_robot1 --speed 0.3 --turn 0.5
  ```
- 可选参数：`--speed`（0.3 m/s）、`--turn`（0.5 rad/s）、`--idle-stop`（3 s，0=关闭）、`--rate`（20 Hz）。
- 重要：Nav2 运行时 `velocity_smoother`（20 Hz）经 `fake_vel_transform` 持续向 `/<ns>/cmd_vel` 发零速，会覆盖 WASD 指令。手动驾驶前须切到"仅仿真"模式：`scripts/start_manual_only.sh`（停全栈 → 只起 `bringup_sim.launch.py` → 解暂停 → 校验 `/clock`），再在另一终端跑 `teleop_wasd.py`；恢复导航模式用 `start_task_new_stack.sh --rviz`。

## 图形化驾驶面板（2026-12-23，无需回到终端）
- `scripts/drive_panel.py`：tkinter 图形窗口，鼠标操控 `/<namespace>/cmd_vel`（绕过 Nav2），开箱即用无需额外装包（`python3-tk` 已装）。
- 交互：左侧虚拟摇杆（按住拖动，松开即停；左右方向可切换"转向/横移"），右侧 9 个方向按钮（按住移动、松开即停）+ 大红急停键 + 前进/转向速度滑块；窗口失焦/关闭自动发零速停车。
- 桌面图标：`~/桌面/机器人驾驶面板.desktop`（双击即开、不弹终端，自动 source ROS 环境；源模板 `scripts/drive_panel.desktop`）。
- 前提：先运行 `scripts/start_manual_only.sh` 切到"仅仿真"模式（Nav2 停止、`cmd_vel` 无争用），再打开面板；面板与 Gazebo 窗口并排放桌面，全程鼠标驾驶，不用回终端。
- 命令行启动：
  ```bash
  source /opt/ros/humble/setup.bash
  /usr/bin/python3 ~/navigation_task/scripts/drive_panel.py \
    --namespace red_standard_robot1 --speed 0.3 --turn 0.5
  ```

### 车头方向补偿 & 桌面图标修复（2026-12-23 晚）
- **方向问题根因**：`robot_base` 的 `ChassisController::update()` 把收到的 `cmd_vel.linear.x/y` 当作**云台坐标系**速度，再按 `cur_yaw_`（= `gimbal_yaw_odom_joint + gimbal_yaw_joint`，云台相对车头的夹角）旋转到车体系：
  `v_body = R(+cur_yaw_) * v_cmd`。因此直发 `linear.x` 会沿云台"正前方"走，而不是车头方向。
- **修复**：`drive_panel.py` 与 `teleop_wasd.py` 均订阅 `/<ns>/joint_states` 实时算 `cur_yaw_`，默认 `--frame body` 做逆向旋转补偿 `v_cmd = R(-cur_yaw_) * v_body`，使前进严格沿车头；面板提供"前进参考：车头/云台"单选可切换，状态行显示云台偏角。`--frame gimbal` 可退回 raw 模式。数学已验证（云台 +90° 前进仍沿车头 x）。
- **桌面图标无响应修复**：`.desktop` 的 `Exec` 原先内嵌 `bash -c 'source ...; ...'` 引号嵌套，桌面启动器解析易失败；改为独立启动脚本 `scripts/launch_drive_panel.sh`（含全部环境变量与 `/tmp/drive_panel.log` 日志），`.desktop` 的 `Exec` 直接指向它。已重新部署到 `~/桌面/机器人驾驶面板.desktop` 并 `trusted=true`。
- 兜底启动：若双击仍无反应，按 `Alt+F2` 输入 `/home/dai/navigation_task/scripts/launch_drive_panel.sh`，或终端直接执行该脚本；排错看 `/tmp/drive_panel.log`。

## 实时误差查看（2026-12-27）
- 脚本：`scripts/error_monitor.py`，读取 `/<ns>/tf` 与 `/<ns>/tf_static`，实时打印 `map` 系下实际位姿与目标位姿的误差。
- 位置误差 = 欧氏距离，测量帧 `map -> gimbal_yaw_fake`（与 `send_goal.py` 的 `position_error_m` 一致）。
- 朝向误差分别显示：`nav_yaw`（`map -> gimbal_yaw_fake`，Nav2 测量帧，对应 `send_goal.py` 的 `yaw_error_rad`）与 `car_head`（`map -> base_footprint`，真实车头朝向，对应 `rotate_in_place.py` 的 `yaw_error_deg`）。云台有偏角时两者不同。
- 用法（在栈运行时，你自己的终端）：
  ```bash
  /usr/bin/python3 ~/navigation_task/scripts/error_monitor.py \
    --namespace red_standard_robot1 --x 3.6 --y -4.1 --yaw 0.0
  ```
  参数：`--yaw`（弧度）、`--rate`（默认 5 Hz）、`--duration`（0=持续到 Ctrl+C）、`--tolerance-m`（默认 0.15）、`--tolerance-deg`（默认 20）。
- 输出示例：`t=  12.3s pos=( +3.589, -3.972) err_pos=0.128m nav_yaw=  -1.4deg err=  +1.4deg | car_head= -42.5deg err= +42.5deg OK`
- 事后查看：`records/*.json` 中的 `stop_pose`、`position_error_m`、`yaw_error_rad`（旋转脚本为 `yaw_error_deg`）；`tf2_echo` 可直接看原始变换：
  ```bash
  ros2 run tf2_ros tf2_echo map gimbal_yaw_fake
  ros2 run tf2_ros tf2_echo map base_footprint
  ```

### 虚拟摇杆全向模式（2026-12-27）
- `drive_panel.py` 默认摇杆模式为 **全向移动（omni）**：拖动方向 = 车体系平移方向（上=前进、右=右移、右上=右前斜移、下=后退…），拖动幅度按比例决定速度（最大为"前进速度"滑块值），松开即停；摇杆盘新增 8 方向刻度与"前"字提示。
- 保留可切换的 **前进+转向（turn）** 旧模式（上/下=前进后退，左/右=转向），通过摇杆下方单选切换；左右转也可用 `↶ 左转 / ↷ 右转` 按钮（按住）。
- 斜向方向按钮同步改为全向平移：`↖ 左前=(+x,+y)`、`↗ 右前=(+x,-y)`、`↘ 右后=(-x,-y)`，斜向速度模长已归一化不超过"前进速度"。
- 云台偏角补偿（`--frame body`，默认）不变：前进/斜移始终相对车头方向，与云台偏角无关。
