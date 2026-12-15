# 04 实车参数切换清单

口径：只改"仿真时钟/仿真频率"相关的项，其余数值与仓库逐字一致，便于仿真/实车同参数对比。
所有副本放在 `params/`，**仓库现有配置未改动**（本目录只新增副本）。

## 1. 配置副本

| 副本 | 来源 | 改动 |
|---|---|---|
| `config/ekf.yaml` | `src/diffbot_bringup/config/ekf.yaml` | `frequency` 10→50；新增 `use_sim_time: false` |
| `config/slam_toolbox.yaml` | `src/diffbot_bringup/config/slam_toolbox.yaml` | `transform_publish_period` 0.1→0.02；新增 `use_sim_time: false` |
| `config/nav2_params.yaml` | `src/diffbot_nav/config/nav2_params.yaml` | 13 处 `use_sim_time: True`→`False` |
| `launch/bringup.launch.py` | `src/diffbot_bringup/launch/bringup.launch.py` | 默认 `use_sim/use_sim_time/gui` 改实车；`ekf_params` 指向本目录副本 |
| `launch/mapping.launch.py` | `src/diffbot_bringup/launch/mapping.launch.py` | 同上 + `slam_params` 指向副本 + 给 bringup 传 `ekf_params` |
| `launch/localization.launch.py` | `src/diffbot_bringup/launch/localization.launch.py` | 同上 + 给 bringup 传 `ekf_params` |
| `launch/nav.launch.py` | `src/diffbot_nav/launch/nav.launch.py` | 默认值改实车；`params_file` 指向副本；给 bringup 传 `ekf_params` |

## 2. 逐项改动（仓库路径:行号 → 新值）

### 2.1 频率与定时器

| 仓库文件:行 | 原值 | 新值 | 依据 |
|---|---|---|---|
| `src/diffbot_bringup/config/ekf.yaml:20` | `frequency: 10.0` | `50.0` | 实车用系统时钟，不受仿真 `/clock` 10 Hz 限制；规格书输出 50 Hz |
| `src/diffbot_bringup/config/slam_toolbox.yaml:26` | `transform_publish_period: 0.1` | `0.02` | 实车定时器真正生效，`map->odom` 50 Hz |

### 2.2 `use_sim_time`（YAML）

| 仓库文件:行 | 原值 | 新值 |
|---|---|---|
| `src/diffbot_nav/config/nav2_params.yaml:13` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:72` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:136` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:140` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:144` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:203` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:242` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:273` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:282` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:293` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:303` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:329` | `True` | `False` |
| `src/diffbot_nav/config/nav2_params.yaml:333` | `True` | `False` |

### 2.3 `use_sim_time`（launch 默认值）

| 仓库文件:行 | 原值 | 新值 | 副本 |
|---|---|---|---|
| `src/diffbot_bringup/launch/bringup.launch.py:93` | `use_sim=true` | `false` | `launch/bringup.launch.py` |
| `src/diffbot_bringup/launch/bringup.launch.py:96` | `use_sim_time=true` | `false` | 同上 |
| `src/diffbot_bringup/launch/bringup.launch.py:99` | `gui=true` | `false` | 同上 |
| `src/diffbot_bringup/launch/mapping.launch.py:55` | `use_sim=true` | `false` | `launch/mapping.launch.py` |
| `src/diffbot_bringup/launch/mapping.launch.py:58` | `use_sim_time=true` | `false` | 同上 |
| `src/diffbot_bringup/launch/mapping.launch.py:61` | `gui=true` | `false` | 同上 |
| `src/diffbot_bringup/launch/localization.launch.py:86` | `use_sim=true` | `false` | `launch/localization.launch.py` |
| `src/diffbot_bringup/launch/localization.launch.py:89` | `use_sim_time=true` | `false` | 同上 |
| `src/diffbot_bringup/launch/localization.launch.py:92` | `gui=true` | `false` | 同上 |
| `src/diffbot_nav/launch/nav.launch.py:159` | `use_sim=true` | `false` | `launch/nav.launch.py` |
| `src/diffbot_nav/launch/nav.launch.py:160` | `use_sim_time=true` | `false` | 同上 |

## 3. 未生成副本的 `use_sim_time` 出现点（有意保留）

| 文件:行 | 原因 |
|---|---|
| `src/diffbot_bringup/launch/mapping_cartographer.launch.py:84` | 任务书建图最终要换 gmapping/cartographer，属于后续替换链路，本次不扩范围 |
| `src/diffbot_nav/launch/nav_slam.launch.py:128` | 仿真用的"导航+在线 SLAM"入口；实车若启用，需同样把 127/128 两行默认值改 false |
| `src/diffbot_nav/launch/nav_gui.launch.py:32,45` | 依赖 Gazebo GUI/RViz 的仿真交互入口，实车不用 |
| `src/diff_chassis/launch/gazebo.launch.py:106` | Gazebo 专用 |
| `src/diff_chassis/config/ros2_control.yaml:13` | 仿真控制器配置；实车用 `ros2_control/real_ros2_control.yaml`（`use_sim_time: false`） |
| `src/latched_goal_shim/config/nav2_dwa_v3.yaml`（14 处） | V3 实验叠加层，不属于实车 bringup 链路 |
| `src/diffbot_nav/scenes/{person,scene}_driver.py:268/22` | 仿真场景驱动，实车不启动 |

## 4. 实车还要一起确认的三项（不是本文副本能覆盖的）

1. **`enable_odom_tf: false`**：`diff_drive_controller` 与底盘节点都不能发 `odom->base_footprint`，
   `ros2_control/real_ros2_control.yaml:44` 已显式 false；用 `diffbot_base` 时对应
   `diffbot_base.yaml:31 publish_tf: false`。
2. **`cmd_vel_timeout`**：实车 0.5 s，与固件 500 ms 断链保护对齐；Nav2 的 velocity_smoother
   输出低于 2 Hz 时会被底盘判为断链而停车，调试时注意 `ros2 topic hz /cmd_vel`。
3. **AMCL 参数**：`src/diffbot_bringup/config/amcl.yaml` 本身不含 `use_sim_time`，
   由 launch 注入；实车副本沿用它，`use_sim_time` 由 `localization.launch.py` 统一传 false。

## 5. 使用方式

```bash
source /opt/ros/humble/setup.bash
source /home/hhf/bishe/diff-robot-navigation/install/setup.bash

# 实车建图（先起底盘 diffbot_base 或 real_control，再起本 launch）
ros2 launch real_bringup/params/launch/mapping.launch.py

# 实车定位（需要先验地图）
ros2 launch real_bringup/params/launch/localization.launch.py \
  map:=/path/to/map.yaml

# 实车导航
ros2 launch real_bringup/params/launch/nav.launch.py \
  map:=/path/to/map.yaml
```

> 副本是"实车专用入口"：默认值已改成实车，仍可显式 `use_sim:=true use_sim_time:=true` 回到仿真。
> 副本入库后放在 `params/`，不改仓库现有配置；正式合并进主链路时按上表逐行改仓库文件，而不是整文件覆盖。
