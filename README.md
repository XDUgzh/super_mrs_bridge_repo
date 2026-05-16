# super_mrs_bridge

把官方 [HKU-MARS/SUPER](https://github.com/hku-mars/SUPER) 主算法接入 CTU MRS 仿真系统的适配包。

当前主链路是：

`RViz 2D Nav Goal / Publish Point -> /planning/click_goal -> 官方 SUPER FSM + ROG-Map -> /planning_cmd/poly_traj -> MRS trajectory_reference -> PX4`

这个仓库不是重新实现 SUPER，而是做三件事：

1. 保留官方 SUPER 的 `FSM + ROG-Map + SuperPlanner` 主逻辑。
2. 用 `super_mrs_bridge_node` 把 SUPER 输出适配到 MRS 控制接口。
3. 补齐 MRS 侧运行这条链所需的模型、会话、RViz 和上游兼容补丁。

## 当前能力

- Gazebo 里使用小机型 `f330_agile` 运行森林场景。
- RViz 可显示实时世界系点云地图：
  - `/uav1/cloud_registered`
  - `/super_fsm_node/rog_map/inf_occ`
- 在 RViz 中点 `2D Nav Goal` 或 `Publish Point` 可以给飞机设置终点。
- 官方 SUPER 会接手局部建图、重规划、轨迹生成。
- MRS 负责状态估计、MpcTracker 跟踪、Se3Controller 控制、PX4 内环执行。

## 当前已知限制

- 密树林区域仍可能失败，表现通常是：
  - 轨迹过于保守，推进慢
  - 贴树余量不足时仍可能撞树
- 仿真里当前实际 3D 雷达模型是 `OS1-16`，只是过滤链命名沿用了 `mid360`。
- 这个仓库包含的是适配层和上游补丁，不直接替代官方 SUPER 仓库。

## 仓库结构

- `launch/`
  - 官方 SUPER 接入 MRS 的启动入口
- `config/`
  - bridge 参数和 SUPER 规划参数
- `scripts/`
  - `super_mrs_bridge_node`
  - `rviz_goal_relay.py`
  - `cloud_registered_relay.py`
- `integration/mrs_octomap_freecam/`
  - 会话、RViz、MRS 控制配置、点云过滤配置
- `integration/mrs_uav_custom_models/`
  - `f330_agile` 模型和 PX4 airframe
- `patches/super_upstream_compat.patch`
  - 官方 SUPER 的必要兼容补丁
- `tools/install_into_workspace.sh`
  - 一键把本仓库内容安装到已有 MRS 工作区

## 前提条件

下面步骤假设你已经有一个能正常编译和运行的 MRS Noetic 工作区，例如：

```bash
~/workspace
```

并且至少包含这些基础包：

- `mrs_uav_system`
- `mrs_uav_gazebo_simulation`
- `mrs_uav_core`
- `mrs_uav_px4_api`
- `mrs_uav_status`
- `mrs_uav_autostart`
- `mrs_uav_custom_models`
- `mrs_pcl_tools`
- `mrs_octomap_mapping_planning`

还需要系统里有：

- `pkg-config`
- `yaml-cpp`
- `tmuxinator`
- `rg` 或 `grep`

## 安装

### 1. 克隆官方 SUPER

建议直接克隆到 MRS 工作区的 `src/` 下：

```bash
cd ~/workspace/src
git clone git@github.com:hku-mars/SUPER.git SUPER_upstream
```

### 2. 克隆本仓库

```bash
cd ~/workspace/src
git clone <你的仓库地址> super_mrs_bridge
```

如果你不想把仓库直接放到 `src/super_mrs_bridge`，也可以克隆到别的位置，然后用安装脚本同步进去。

### 3. 安装适配层和集成文件

```bash
cd ~/workspace/src/super_mrs_bridge
./tools/install_into_workspace.sh ~/workspace ~/workspace/src/SUPER_upstream
```

这个脚本会做这些事：

1. 把当前仓库同步到 `~/workspace/src/super_mrs_bridge`
2. 给 `~/workspace/src/SUPER_upstream` 打兼容补丁
3. 复制 `mrs_octomap_freecam` 会话和配置
4. 复制 `f330_agile` 模型与 PX4 airframe
5. 把会话里的绝对路径改成你的工作区路径

### 4. 编译

```bash
source /opt/ros/noetic/setup.bash
cd ~/workspace
catkin build super_mrs_bridge super_planner rog_map mission_planner
source ~/workspace/devel/setup.bash
```

## 使用

### 1. 启动仿真

```bash
tmuxinator start -p ~/workspace/mrs_octomap_freecam/session_highspeed.yml
```

会启动这些核心组件：

- Gazebo forest world
- `f330_agile` 机体
- MRS core / PX4 / MAVROS
- 点云过滤和世界系点云注册
- 官方 `super_fsm_node`
- `super_mrs_bridge_node`
- RViz

### 2. 在 RViz 里设终点

RViz 启动后：

1. 确认 `Fixed Frame` 是 `uav1/gps_baro_origin`
2. 查看实时地图：
   - `/uav1/cloud_registered`
   - `/super_fsm_node/rog_map/inf_occ`
3. 使用 `2D Nav Goal` 或 `Publish Point`
4. 在地图上点击目标位置

默认点击高度：

- 由 `launch/super_mrs_official.launch` 中 `rviz_goal_altitude` 决定
- 默认值是 `1.8`

点击后数据链路是：

`/move_base_simple/goal` 或 `/clicked_point`  
-> `rviz_goal_relay.py`  
-> `/planning/click_goal`  
-> `super_fsm_node`

### 3. Gazebo 视角

当前会话默认在 Gazebo 打开后执行第三视角跟随：

```bash
gz camera -c gzclient_camera -f uav1
```

## 调试

先看这几个窗口：

- `gazebo`
- `core`
- `mapplan`
- `super_fsm`
- `rviz`

再看这几个主题：

```bash
source /opt/ros/noetic/setup.bash
source ~/workspace/devel/setup.bash

rostopic hz /uav1/cloud_registered
rostopic echo -n 1 /planning/click_goal
rostopic echo -n 1 /planning_cmd/poly_traj
rostopic echo -n 1 /uav1/mavros/state
rostopic echo -n 1 /uav1/control_manager/diagnostics
```

详细调试流程见：

- [docs/debugging.md](docs/debugging.md)

## 需要调哪个代码

### 1. 轨迹桥接逻辑

文件：

- `scripts/super_mrs_bridge_node`

用途：

- 接 `/planning_cmd/poly_traj`
- 采样轨迹
- 通过 `trajectory_reference` 交给 MRS

你需要改它的情况：

- MRS 不接受轨迹
- 轨迹采样太稀或太密
- 参考点跳变导致姿态过激

### 2. RViz 点击目标逻辑

文件：

- `scripts/rviz_goal_relay.py`

用途：

- 把 `2D Nav Goal` / `Publish Point` 转成 `PoseStamped`
- 控制默认目标高度

你需要改它的情况：

- 希望根据点击点自带 z 设置目标高度
- 想限制目标高度范围
- 想换输入或输出 topic

### 3. 点云世界系注册

文件：

- `scripts/cloud_registered_relay.py`

用途：

- 把机体系激光点云注册到 `uav1/gps_baro_origin`
- 给官方 ROG-Map 提供世界系点云

你需要改它的情况：

- 点云 frame 不对
- TF 延迟或 frame 树变化
- 点云太大导致 CPU 压力高

### 4. 官方 SUPER click goal 吸附

文件：

- `patches/super_upstream_compat.patch`
- 对应上游源码：`super_planner/src/super_core/fsm.cpp`

用途：

- 解决树林中直接点击树旁或树内时，官方默认单半径吸附失败的问题

你需要改它的情况：

- 点击密林区域时经常提示 `Goal is deeply occupied`
- 想改变可接受目标吸附半径或高度偏移搜索策略

## 关键参数怎么调

### A. 规划参数

文件：

- `config/super_mrs_planner_highspeed.yaml`

最常调的参数：

- `fsm.click_height`
  - 控制 RViz 点击默认高度
- `super_planner.robot_r`
  - 增大更安全，减小更激进
- `super_planner.corridor_bound_dis`
  - 增大离障碍更远，减小更容易过窄缝
- `traj_opt.boundary.max_vel`
  - 速度上限
- `traj_opt.boundary.max_acc`
  - 加速度上限
- `rog_map.virtual_ground_height`
  - 飞机掉高后还能不能继续重规划
- `rog_map.resolution`
  - 地图细度

### B. 桥接参数

文件：

- `config/super_mrs_bridge_official.yaml`

最常调的参数：

- `send_rate_hz`
- `command_timeout`
- `max_reference_step`
- `max_horizontal_reference_step`
- `max_vertical_reference_step`
- `traj_sample_dt`
  - 在 `launch/super_mrs_official.launch` 里设置

### C. MRS 控制约束

文件：

- `integration/mrs_octomap_freecam/config/custom_config_highspeed.yaml`

最常调的参数：

- `forest5.horizontal.speed`
- `forest5.horizontal.acceleration`
- `forest5.vertical.ascending.speed`
- `forest5.vertical.descending.speed`
- `forest5.tilt`

### D. 机体动力学

文件：

- `integration/mrs_octomap_freecam/config/platform_f330_fast.yaml`
- `integration/mrs_uav_custom_models/models/mrs_robots_description/sdf/f330_agile.sdf.jinja`

最常调的参数：

- `uav_mass`
- `force_constant`
- `rpm.max`
- 机臂长度、桨尺寸、机体碰撞体

更详细的参数说明见：

- [docs/parameters.md](docs/parameters.md)

## 常见问题

### 1. `No point cloud input`

说明世界系点云没有喂到 ROG-Map。

先查：

```bash
rostopic hz /uav1/os_cloud_nodelet/points
rostopic hz /uav1/pcl_filter_mid360/points_processed
rostopic hz /uav1/cloud_registered
```

### 2. `Goal is deeply occupied`

说明点击点附近找不到可接受自由点。

先查：

- 目标是不是点在树干内部
- 地图是不是更新太慢
- `fsm.cpp` 的吸附半径是否需要增大

### 3. `Odom below virtual ground`

说明飞机高度已经低于 `rog_map.virtual_ground_height` 附近，FSM 会把当前位置视作非法。

先查：

- 飞机是不是先撞树掉高
- `virtual_ground_height` 是否过高

### 4. MRS 收到轨迹但不跟踪

先查：

- `MpcTracker` 是否激活
- `trajectory_reference` 服务是否存在
- `super_mrs_bridge_node` 是否打印了轨迹装载成功

## 本机已验证的事实

这个仓库当前内容来自本机已经跑通过的版本，主链路已经在这台机器上验证过：

- RViz 点击目标
- SUPER 进入 `WAIT_GOAL -> GENERATE_TRAJ -> FOLLOW_TRAJ`
- `super_mrs_bridge_node` 接收 `poly_traj`
- MRS 执行轨迹

但是要如实说明：

- 极密树林区域仍然可能失败
- 当前更偏保守稳定，不是高速度极限版本

如果你要继续往密树林和更高速度上推，优先改的是 `super_mrs_planner_highspeed.yaml` 和 `custom_config_highspeed.yaml`，不是先改 PX4。 
