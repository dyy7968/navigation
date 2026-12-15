# 仿真导航任务（SMBU 原仿真地图）

本目录对应 `git-alphabet/tasks` 的 `navigation/navigation.md`：任务一单点导航、任务二停发非核心 TF、任务三路点导航。当前完成到**任务一可运行链路搭建与一次实测**；任务一实测结果为 `TIMEOUT`，尚未达到验收要求，原因见“当前状态”。

## 1. 环境与版本

| 项目 | 版本 / 值 |
| --- | --- |
| OS | Ubuntu 22.04.5 LTS (jammy) |
| ROS 2 | Humble (`ros-humble-ros-base 0.10.0-1jammy`) |
| Nav2 | `ros-humble-navigation2 1.1.20-1jammy`，`ros-humble-nav2-bringup 1.1.20-1jammy` |
| 仿真 | Ignition Fortress 1.0.3，`ros-humble-ros-gz-bridge 0.244.27-1jammy` |
| 上游提交 | `pb2025_sentry_nav@9690352`、`rmu_gazebo_simulator@fa5d810`、`pb2025_robot_description@a0541dd`、`rmoss_core@8209ec5`、`rmoss_gazebo@7443ff0` |

工作区：`~/ros_ws`（`colcon build --symlink-install`）。本任务目录：`~/navigation_task`。

### 相对上游的改动

1. 新增 `config/task_config.yaml`（来自任务共享目录 `/mnt/hgfs/navigation_task`），集中写明地图、初始位姿、坐标系、容差、超时。
2. 新增 `scripts/send_goal.py`、`scripts/follow_waypoints.py`、`scripts/export_tf.py` 及诊断/会话脚本；这些是任务客户端与记录工具，不改动上游导航模块。
3. 原软件渲染适配已按 GPU 复跑要求恢复：
   - `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro` 已还原上游配置（livox `20 Hz / 1875`、rplidar `10 Hz / 400`、工业相机启用）；
   - `pb2025_nav_bringup/config/simulation/nav2_params.yaml` 已还原 `ign_sim_pointcloud_tool.horizon_scan: 1875`、`small_gicp_relocalization.max_dist_sq: 3.0`；
   - `run_task1_session.sh` 已移除 `LIBGL_ALWAYS_SOFTWARE=1`；
   - 官方先验点云 `pb2025_nav_bringup/pcd/simulation/rmuc_2025.pcd` 已从上游镜像 `ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2` 的构建层中提取并放回（3,787,687 点，121,206,237 字节，SHA-256 `5e1bda92eacc6bc338b278a7032dfa49cc1a8eb1d1fee83d09d1d726750d717d`），最小占位点云已删除；
   - `rmu_gazebo_simulator/.../simple_competition_1v1.py` 保留 `#!/usr/bin/env python3` 与可执行权限（上游脚本缺 shebang 的修复，与渲染无关）；
   - 额外克隆 `gezp/xmacro` 到 `~/ros_ws/src/xmacro`，启动时加入 `PYTHONPATH`。

> 官方 PCD 与上游配置均已就位，后续只需在带 GPU 的环境直接启动运行。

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

目标点 `(5.0, 0.0)` 在 PGM 上对应像素 `(172, 134)`，栅格值为 254（自由区），满足“空旷区域、与障碍物留距离”的要求。

## 3. 启动与运行命令

在同一终端会话中启动仿真、导航栈与客户端（DDS 跨会话收不到数据，必须同一会话）：

```bash
export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
export DISPLAY=:0
export PYTHONPATH=/home/dai/ros_ws/src/xmacro:/home/dai/ros_ws/src/sdformat_tools:$PYTHONPATH
source /opt/ros/humble/setup.bash
source /home/dai/ros_ws/install/setup.bash

ros2 launch rmu_gazebo_simulator bringup_sim.launch.py &
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False &
```

任务一（目标点 `map` 系 `(5, 0, 0)`，60 s 超时）：

```bash
/usr/bin/python3 ~/navigation_task/scripts/send_goal.py \
  --namespace red_standard_robot1 \
  --x 5.0 --y 0.0 --yaw 0.0 \
  --timeout 60.0 \
  --output ~/navigation_task/records/task1_run1.json
```

一键脚本：`~/navigation_task/scripts/run_task1_session.sh`（启动仿真 + 导航 + 等待定位 + 诊断 + 发目标）。

任务二、任务三的入口脚本已备好，但尚未跑通验收：

```bash
/usr/bin/python3 ~/navigation_task/scripts/export_tf.py \
  --namespace red_standard_robot1 --duration 8 \
  --output ~/navigation_task/tf/before.txt

/usr/bin/python3 ~/navigation_task/scripts/follow_waypoints.py \
  --namespace red_standard_robot1 --timeout 60.0 \
  --waypoints 1.5 0 0 5.0 0 0 5.0 -2.0 0 2.0 -2.0 0 \
  --output ~/navigation_task/records/task3_run1.json
```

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
  "stop_pose": null,
  "position_error_m": null,
  "yaw_error_rad": null,
  "elapsed_s": 204.294,
  "result": "TIMEOUT"
}
```

导航日志关键行：

```text
[bt_navigator]: Begin navigating from current location (0.00, -0.00) to (5.00, 0.00)
[bt_navigator]: [navigate_to_pose] [ActionServer] Client requested to cancel the goal. Cancelling.
[bt_navigator]: Goal canceled
```

定位链路诊断（10 s 窗口，说明传感器→里程计→重定位链路已通）：

```text
/clock: 8170
/red_standard_robot1/livox/lidar: 45
/red_standard_robot1/velodyne_points: 46
/red_standard_robot1/livox/imu: 1817
/red_standard_robot1/cloud_registered: 46
/red_standard_robot1/registered_scan: 44
/red_standard_robot1/odometry: 43
/red_standard_robot1/lidar_odometry: 392
clock sim time: 191.703 -> 200.788
```

## 5. 当前状态与待办

- 已完成 GPU 复跑前的配置恢复：xmacro 传感器参数、`horizon_scan`、`max_dist_sq` 全部回到上游值，脚本去掉软件渲染强制项，并已重新编译 `pb2025_robot_description`、`pb2025_nav_bringup`（exit 0）。
- 官方 `rmuc_2025.pcd` 已获取并验证：从 `ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2` 镜像历史中的 `gdown` 步骤得知 Google Drive 下载地址，因本机无法直连 Drive，改为拉取镜像中对应的构建层提取；`small_gicp_relocalization` 日志确认 `Loaded global map with 3787687 points`。
- 本机实测（无 `/dev/dri`，纯软件渲染）恢复全量上游配置后，Gazebo 与相机/雷达传感器启动成功、导航栈加载官方点云成功，但传感器重负载下 `point_lio` 无里程计输出、`gimbal_yaw_fake↔odom` TF 未连通，未进入导航；已在 3m44s 时手动停止，避免内存耗尽。需要带 GPU 的机器复跑任务一。
- `send_goal.py` 超时判断已改为墙钟（`time.monotonic`），在 GPU 环境复跑时会严格按 60 s 超时退出。

## 6. 目录结构

```text
navigation_task/
├── README.md
├── config/task_config.yaml
├── records/task1_run1.json
├── scripts/
│   ├── send_goal.py
│   ├── follow_waypoints.py
│   ├── export_tf.py
│   ├── diagnose_topics.py
│   ├── wait_for_localization.py
│   └── run_task1_session.sh
└── tf/                    # 任务二 TF 树导出目录（待生成）
```
