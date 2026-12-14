# latched_goal_shim

Nav2 局部规划器的**终点段叠加层**：内嵌 `nav2_rotation_shim_controller::RotationShimController`
（其内部仍是 `dwb_core::DWBLocalPlanner`），只在距终点 0.10 m 内接管控制，其余周期把
`computeVelocityCommands` 原样转发给 shim。

## 解决的问题

旋转锁存前的实测（静态 `acceptance_15x12`，5 轮）：

- shim 自带的 `rotate_to_goal_heading` 只在 `position_goal_checker`（xy 0.10 m）内生效；
  旋转过程中 AMCL 位置漂出 1~2 cm，终点转向分支立即关闭，车停在**路径朝向**而不是终点朝向，
  DWB 又没有 `RotateToGoal`、不能倒车，于是停在目标附近反复微转直到 240 s 超时。
- 典型样本：停在 0.211 m 外、末朝向差 39.4°，30 s 内 44 s 的原地转片段由 BT 的 spin 恢复
  与控制器重试互相抵消。

本包的行为：

1. **闩锁**：`dist <= latch_xy_tolerance` 且 `|yaw_err| > latch_yaw_tolerance` 时置位，
   之后即使估计位置漂出容差也继续转到终点朝向，直到对齐或 `latch_timeout`；
2. **反向恢复**：闩锁中漂出容差（`> latch_xy_tolerance + 5 mm`）时，把终点放到车尾方向、
   低速倒退回流差内（`reenter_tolerance`）再继续转；倒退过程中一旦距离变大即中止并释放闩锁；
3. **远距保护**：闩锁状态下一旦距离终点 > 0.5 m（换轮、换目标、被传送），立即清零；
4. **帧统一**：控制器传进来的位姿在局部代价地图帧（odom），全局路径在 map 帧，
   包内先用 TF 把位姿变换到路径帧再计算，避免"距离恒为 6 m、闩锁永不触发"的坑；
5. 成功判据、goal_checker（xy 0.10 m / yaw 0.0873 rad）完全沿用外部，包内不参与判定。

## 构建

```bash
cd ~/bishe/diff-robot-navigation
colcon build --packages-select latched_goal_shim
source install/setup.bash
```

## 运行

用仓库现有 launch，只把 `params_file` 换成本包的叠加参数：

```bash
ros2 launch diffbot_nav nav.launch.py use_sim:=true use_sim_time:=true gui:=false \
  world:=$PWD/src/diffbot_nav/worlds/acceptance_15x12.world \
  map:=$PWD/src/diffbot_nav/maps/acceptance_15x12.yaml \
  params_file:=$PWD/src/latched_goal_shim/config/nav2_dwa_v3.yaml
```

`config/nav2_dwa_v3.yaml` 与仓库 `diffbot_nav/config/nav2_params.yaml` 只有
`controller_server.FollowPath` 不同：`plugin` 换成 `latched_goal_shim/LatchedGoalShim`，
shim 的 `rotate_to_goal_heading` 置 false（终点段交给本包），并追加下表的闩锁参数；
速度 0.25 m/s、角速度 0.5 rad/s、加速度 1.0/-2.0 m/s²、1.5 rad/s²、critics、代价地图、
AMCL、BT 与 goal_checker 均未改动。

## 参数（`FollowPath.*`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `latch_xy_tolerance` | 0.10 | 闩锁触发半径（与 goal_checker 的 xy 容差一致，但不放宽判定） |
| `latch_yaw_tolerance` | 0.0873 | 触发所需的最小朝向差（rad） |
| `latch_max_remaining` | 0.35 | 仅当剩余路径长度小于该值才允许闩锁，避免中途路过终点误触发 |
| `latch_timeout` | 30.0 | 闩锁最长保持时间（s），超时释放并交回原控制器 |
| `reenter_tolerance` | 0.08 | 反向恢复的目标半径（必须 < `latch_xy_tolerance`） |
| `backup_speed` | 0.08 | 反向恢复线速度（m/s，负向） |
| `latch_rotate_speed` | 0.50 | 闩锁内原地转向角速度上限（rad/s） |
| `latch_max_angular_accel` | 1.5 | 闩锁内角加速度限幅（rad/s²） |

## 事件话题

`/latched_shim/events`（`std_msgs/String`），用于逐轮统计：

- `LATCH_START dist=… yaw_err=… remaining=…`
- `LATCH_BACKUP dist=…` / `LATCH_BACKUP_ABORT dist=… start=…`
- `LATCH_REENTER dist=…`
- `LATCH_ALIGNED dist=… yaw_err=…`
- `LATCH_TIMEOUT dist=… yaw_err=…`
- `LATCH_RESET_FAR dist=…`（跨轮/换目标时的清零）

实验记录与数据见 `docs/实验记录_2026-12-14_DWA终点闩锁与反向恢复.md`。
