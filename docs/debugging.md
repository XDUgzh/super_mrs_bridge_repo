# 调试指南

## 关键节点

- `super_fsm_node`：官方 SUPER 的 FSM 入口，负责接 click goal、建图、重规划、轨迹切换。
- `super_mrs_bridge_node`：把 `/planning_cmd/poly_traj` 和 `/planning/pos_cmd` 转成 MRS 可执行参考。
- `rviz_goal_relay`：把 RViz 的 `2D Nav Goal` / `Publish Point` 转成 `/planning/click_goal`。
- `uav1_cloud_registered_relay`：把机体系激光点云注册到 `uav1/gps_baro_origin` 世界系。

## 常用检查命令

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/devel/setup.bash

rosnode list | rg 'super|bridge|goal_relay|cloud_registered'
rostopic info /planning/click_goal
rostopic hz /uav1/cloud_registered
rostopic echo -n 1 /planning_cmd/poly_traj
rostopic echo -n 1 /uav1/mavros/state
rostopic echo -n 1 /uav1/control_manager/diagnostics
```

## 故障定位顺序

### 1. 点击 RViz 没反应

先看：

```bash
rostopic echo -n 1 /planning/click_goal
```

如果没有消息：

- 检查 RViz 是否使用 `2D Nav Goal` 或 `Publish Point`
- 检查 `rviz_goal_relay` 是否运行
- 检查 RViz 的 `Fixed Frame` 是否为 `uav1/gps_baro_origin`

### 2. 收到 goal 但 SUPER 不规划

重点看：

- `/uav1/cloud_registered` 是否有频率
- `super_fsm_node` 日志是否有：
  - `No point cloud input`
  - `Goal is deeply occupied`
  - `Odom below virtual ground`

对应处理：

- 没点云：先修 `os_cloud_nodelet/points -> pcl_filter -> cloud_registered_relay`
- `deeply occupied`：优先检查地图刷新和目标是否点在树干内部
- `virtual ground`：调低 `rog_map.virtual_ground_height`

### 3. SUPER 有轨迹但飞机不动

看：

```bash
rostopic echo -n 1 /planning_cmd/poly_traj
rostopic echo -n 1 /uav1/control_manager/diagnostics
```

如果 `poly_traj` 有数据但 `tracking_trajectory: false`：

- 检查 `super_mrs_bridge_node` 日志是否有 trajectory reject
- 检查 `trajectory_reference` / `start_trajectory_tracking` 服务是否存在
- 检查当前 tracker 是否为 `MpcTracker`

### 4. 飞机撞树或密林中停滞

先分清是：

- 规划失败：`FOLLOW_TRAJ` 没进去，或者频繁 `PLAN_FROM_REST failed`
- 跟踪失败：`poly_traj` 正常，但飞机姿态误差大、掉高、触发 failsafe

建议检查：

- `super_mrs_planner_highspeed.yaml`
  - `robot_r`
  - `corridor_bound_dis`
  - `max_vel`
  - `max_acc`
- `custom_config_highspeed.yaml`
  - `forest5.horizontal.speed`
  - `forest5.vertical.*`
  - `tilt`
- `platform_f330_fast.yaml`
  - `uav_mass`
  - `rpm.max`

## 主要源码入口

- 轨迹桥接：`scripts/super_mrs_bridge_node`
- RViz 目标接入：`scripts/rviz_goal_relay.py`
- 点云注册：`scripts/cloud_registered_relay.py`
- SUPER click goal 吸附逻辑：`patches/super_upstream_compat.patch` 中的 `super_planner/src/super_core/fsm.cpp`
