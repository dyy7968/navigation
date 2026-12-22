# 仿真导航任务（SMBU 原仿真地图）

本目录对应 `git-alphabet/tasks` 的 `navigation/navigation.md`：任务一单点导航、任务二停发非核心 TF、任务三路点导航。三项任务均已在当前环境完成并留有运行记录。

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

- 修改前 TF 树：`tf/before.txt`（27 条边，包含相机两条静态变换）；
- 修改后 TF 树：`tf/after.txt`（25 条边）；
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
navigation_task/
├── README.md
├── config/task_config.yaml
├── records/
│   ├── task1_run1.json
│   ├── task2_run1.json
│   └── task3_run1.json
├── scripts/
│   ├── send_goal.py
│   ├── follow_waypoints.py
│   ├── export_tf.py
│   ├── diagnose_topics.py
│   ├── wait_for_localization.py
│   ├── tf_utils.py
│   ├── run_task1_session.sh
│   ├── run_task1_before_tf.sh
│   ├── run_task2_after_tf.sh
│   └── run_task3_session.sh
└── tf/
    ├── before.txt
    ├── after.txt
    ├── stop_list.md
    ├── stop_camera_tf.patch
    ├── simulation_robot.before.sdf.xmacro
    └── simulation_robot.after.sdf.xmacro
```

## 自动看门狗（可选）
- 启动：`systemd-run --user --wait --collect /bin/bash -c 'exec /home/dai/navigation_task/scripts/watch_task_new_stack.sh'`
- 或前台运行：`~/navigation_task/scripts/watch_task_new_stack.sh`
- 停止：`touch /tmp/task_watchdog.stop`
- 日志：`/tmp/task_watchdog.log`、`/tmp/task_watchdog_stack.log`，当前健康快照：`/tmp/task_watchdog_health.log`
- 行为：每 8 秒探测 `/clock`、`cloud_registered` 和 `fake_vel_transform.init_spin_speed`；连续 2 次异常则 `--stop` 后自动重启整套仿真+导航并等待定位与 Nav2 生命周期激活。
