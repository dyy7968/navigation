# 任务二：停发非核心 TF 清单

## 修改前后对比

- 修改前 TF 树：`tf/before.txt`（27 条边）
- 修改后 TF 树：`tf/after.txt`（25 条边）
- 修改方式：在 `pb2025_robot_description/resource/xmacro/simulation_robot.sdf.xmacro`
  中注释掉 `industrial_camera` 的 `xmacro_block`，重新编译 `pb2025_robot_description`。
  该 SDF 会经 `sdformat_tools.UrdfGenerator` 转成 URDF 交给 `robot_state_publisher`，
  因此相机 link/joint 对应的两条静态 TF 不再发布。
- 可应用补丁：`tf/stop_camera_tf.patch`
- 修改前后快照：`tf/simulation_robot.before.sdf.xmacro`、`tf/simulation_robot.after.sdf.xmacro`

## 停发的变换

| # | parent -> child | 类型 | 停发依据 |
| --- | --- | --- | --- |
| 1 | `gimbal_pitch -> front_industrial_camera` | static | 这是工业相机模型的固定安装关节，只服务于相机传感器；Nav2 的定位、代价地图、规划器、控制器均不查询该坐标系，也不订阅相机图像。 |
| 2 | `front_industrial_camera -> front_industrial_camera_optical_frame` | static | 这是相机光学坐标系（供图像/相机内参使用）；导航链路不引用 `*_optical_frame`，删除相机模型后随父坐标系一并消失。 |

`diff -u tf/before.txt tf/after.txt` 只包含以上两条边，无其他 TF 变化。

## 导航实际查询的坐标系与变换

| 模块 | 使用的坐标系 / 变换 | 依据 |
| --- | --- | --- |
| 定位输入链路 | 雷达 `front_mid360`、`base_footprint`、`gimbal_yaw`、`odom`、`map`；依赖 `chassis -> front_mid360`、`odom -> base_footprint`、`map -> odom` | `loam_interface`、`sensor_scan_generation`、`small_gicp_relocalization`、`fake_vel_transform` 参数 |
| 定位输出 | `small_gicp_relocalization` 发布 `map -> odom`；`loam_interface`/`sensor_scan_generation` 发布 `odom` 系及车体/雷达相关 TF | `nav2_params.yaml` 中 `map_frame: map`、`odom_frame: odom`、`base_frame: base_footprint` |
| 速度参考 | `fake_vel_transform` 发布 `gimbal_yaw -> gimbal_yaw_fake`，供全向解耦后的导航坐标系使用 | `robot_base_frame: gimbal_yaw`、`fake_robot_base_frame: gimbal_yaw_fake` |
| 全局代价地图 | `map -> gimbal_yaw_fake`（及 `map -> odom -> ... -> gimbal_yaw_fake` 链） | `global_costmap.global_frame: map`、`robot_base_frame: gimbal_yaw_fake` |
| 局部代价地图 | `odom -> gimbal_yaw_fake` | `local_costmap.global_frame: odom`、`robot_base_frame: gimbal_yaw_fake` |
| 全局规划器 / BT Navigator | 在 `map` 系规划，查询 `map -> gimbal_yaw_fake` | `bt_navigator.global_frame: map`、`robot_base_frame: gimbal_yaw_fake` |
| 局部控制器 | 在 `odom` 系跟踪路径，查询 `odom -> gimbal_yaw_fake` | `controller_server.odom_topic: odometry`、局部代价地图 `odom` 系 |
| 路点跟随 | 复用 `navigate_to_pose` 目标，坐标系同 BT/规划/控制器：`map` 系目标 + `gimbal_yaw_fake` 车体位姿 | `waypoint_follower` 委托 Nav2 `NavigateToPose` action |

所有 `nav2_params.yaml` 中的 `frame_id/global_frame/robot_base_frame/lidar_frame/map_frame/odom_frame/base_frame` 均不包含
`front_industrial_camera` 或 `front_industrial_camera_optical_frame`，因此这两条边对任务一导航不是必需依赖，可停发。

## 修改后复跑结果

同一目标点 `map (5.0, 0.0, yaw 0.0)`，结果见 `records/task2_run1.json`：

- 动作结果：`SUCCEEDED`
- 位置误差：`0.1122 m`（<= 0.15 m）
- 朝向误差：`0.0053 rad`（<= 0.35 rad）
- 耗时：`14.708 s`（<= 60 s）
