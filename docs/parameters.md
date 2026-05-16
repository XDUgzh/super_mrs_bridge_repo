# 参数说明

## 1. `config/super_mrs_planner_highspeed.yaml`

这是官方 SUPER 在 MRS 上运行时的主规划参数。

### `fsm`

- `click_goal_topic`
  - 功能：FSM 接收终点的 topic
  - 现值：`/planning/click_goal`
- `click_height`
  - 功能：RViz 点击没有显式 z 时，SUPER 使用的默认目标高度
  - 调大：更容易走高通道
  - 调小：更倾向穿低矮通道
- `replan_rate`
  - 功能：FSM 重规划频率
  - 调大：响应更快，但 CPU 负担更高

### `super_planner`

- `robot_r`
  - 功能：规划安全半径
  - 调大：更保守，撞树风险降低，但更容易找不到路
  - 调小：更激进，推进更快，但更容易擦树
- `corridor_bound_dis`
  - 功能：安全走廊边界余量
  - 调大：轨迹更离障碍远
  - 调小：更容易穿窄缝
- `safe_corridor_line_max_length`
  - 功能：安全走廊单段最大长度
  - 调小：轨迹更细碎，适合密林
- `planning_horizon`
  - 功能：单次规划前视距离
  - 调大：更激进，远期更强
  - 调小：更稳，但可能推进慢
- `max_vel`
  - 功能：轨迹最大速度
- `max_acc`
  - 功能：轨迹最大加速度

### `rog_map`

- `resolution`
  - 功能：占据地图体素分辨率
  - 调小：地图更细，CPU 更高
- `inflation_resolution`
  - 功能：膨胀分辨率
- `inflation_step`
  - 功能：膨胀层数
- `map_size`
  - 功能：局部滑窗地图大小
- `virtual_ground_height`
  - 功能：允许规划的虚拟地面下界
  - 太高时，飞机掉高后会触发 `Odom below virtual ground`
- `virtual_ceil_height`
  - 功能：允许规划的顶部高度

## 2. `config/super_mrs_bridge_official.yaml`

这是官方 SUPER 输出适配到 MRS 的桥接参数。

- `send_rate_hz`
  - 功能：参考流发送频率
- `command_timeout`
  - 功能：上游命令超时阈值
- `min_altitude` / `max_altitude`
  - 功能：桥接层允许下发的高度边界
- `max_reference_step`
  - 功能：单次参考点变化总限幅
- `max_horizontal_reference_step`
  - 功能：水平参考变化限幅
- `max_vertical_reference_step`
  - 功能：垂直参考变化限幅
- `poly_traj_delivery`
  - 功能：多项式轨迹如何交给 MRS
  - 当前：`trajectory_reference`
- `fallback_to_stream_on_trajectory_reject`
  - 功能：MRS 拒绝轨迹时是否退回 reference stream
  - 当前：`false`

## 3. `integration/mrs_octomap_freecam/config/custom_config_highspeed.yaml`

这是 MRS 控制和约束配置。

- `forest5.horizontal.speed`
  - 功能：MRS 允许的水平速度上限
- `forest5.vertical.ascending.speed`
  - 功能：上升速度上限
- `forest5.vertical.descending.speed`
  - 功能：下降速度上限
- `forest5.tilt`
  - 功能：最大允许倾角
  - 调大：激进，但更容易姿态超限
- `obstacle_bumper.enabled`
  - 功能：MRS 自带 bumper
  - 当前关闭，避免与 SUPER 的规划策略冲突
- `mpc_tracker.collision_avoidance.enabled`
  - 功能：MpcTracker 内部避障
  - 当前关闭，避免与 SUPER 重复决策

## 4. `integration/mrs_octomap_freecam/config/platform_f330_fast.yaml`

这是机体动力学模型配置。

- `uav_mass`
  - 功能：整机质量
- `rpm.max`
  - 功能：电机最大转速
- `force_constant`
  - 功能：推力常数

如果你改机体尺寸或动力系统，优先从这个文件和 `f330_agile.sdf.jinja` 一起改。
