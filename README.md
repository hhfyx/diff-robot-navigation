# 两轮差速移动机器人 定位导航与路径规划系统

> 本科毕业设计项目 · 基于 ROS 2 Humble + Nav2 的差速底盘自主导航系统

## 项目简介

在一台自制的两轮差速移动机器人上，实现完整的**建图、定位、路径规划与避障**功能，并对六种规划算法（全局 3 种、局部 3 种）做同条件横向对比。

**这不是算法研究项目。** 目标是把成熟组件正确集成、参数整到能跑，并用可复现的实验数据说明取舍。

## 目标硬件

| 项目 | 参数 |
|---|---|
| 底盘 | 两轮差速 + 前后万向轮 |
| 整机质量 | 3.53 kg |
| 车体外廓 | 440 × 440 mm |
| 驱动轮 | 直径 126 mm |
| 轮距 | 422.3 mm（模型实测，固件默认 330 需标定） |
| 主控 | STM32F103C8T6 |
| 激光雷达 | RPLIDAR A2，扫描面离地 335 mm |
| IMU | WHEELTEC H30 mini |

## 软件栈

- Ubuntu 22.04 LTS
- ROS 2 Humble Hawksbill
- Nav2（navigation2）
- Cartographer（建图，slam_toolbox 作对照）/ AMCL（定位）
- robot_localization（EKF 融合）
- Gazebo（仿真）
- ros2_control（底盘控制）

---

## 快速开始

### 1. 安装依赖

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-gazebo-ros-pkgs ros-humble-xacro \
  ros-humble-teleop-twist-keyboard \
  ros-humble-rmw-cyclonedds-cpp \
  python3-colcon-common-extensions
```

### 2. 编译

```bash
mkdir -p ~/robot_ws/src && cd ~/robot_ws/src
git clone <本仓库地址> robot_project
cd ~/robot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

> **必须用 Release**。Debug 会让局部规划周期从 20 ms 恶化到 60 ms 以上，导致控制抖动。

### 3. 验证环境（关键一步）

先跑官方示例，确认整条链路可用：

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch nav2_bringup tb3_simulation_launch.py
```

能在地图上点目标点并导航 = 环境正常。**这一步不通，不要往下做。**

### 4. 查看本项目的机器人模型

```bash
ros2 launch diff_chassis_description display.launch.py
```

---

## 目录结构

```
.
├── README.md                          本文件
├── docs/                              文档
│   ├── 任务书_导师版.docx             ★ 导师正式任务书（最高优先级）
│   ├── 执行计划_按导师任务书.xlsx       ★ 24 周计划（2026.12–2027.05）
│   ├── 技术规格书.md / .docx          技术规格与故障速查
│   ├── 开题报告.docx
│   ├── 实验记录_2026-12-14_*.md        局部规划对比、DWA 终点闩锁
│   ├── 实验记录_2026-12-15_*.md        闭环跟踪对比与 AMCL 长距离对照
│   ├── 实验数据_2026-12-14/            规划对比与三场景批量导航数据
│   ├── 实验数据_2026-12-15/            Nav2 闭环跟踪与 AMCL 长距离数据
│   ├── 论文缺图清单.md                 论文待补图、来源与当前状态
│   ├── 论文插图/                       论文成图（PNG + PDF/SVG）与生成脚本
│   └── README.md                      文档索引与进度对照
├── src/                               ROS 2 工作空间
│   ├── diff_chassis/                  机器人描述
│   │   ├── urdf/                      xacro 主模型 + 原始导出
│   │   ├── meshes/                    6 个 STL
│   │   ├── launch/                    display / gazebo
│   │   └── config/                    ros2_control.yaml 等
│   ├── diffbot_control/               底盘驱动
│   │   ├── diffbot_system.cpp         Gazebo 硬件接口（已完成）
│   │   └── diffbot_serial_system.cpp  实车串口（骨架，待实现）
│   ├── diffbot_bringup/               顶层启动
│   │   ├── launch/                    bringup / mapping / localization
│   │   └── config/                    ekf / amcl / cartographer / slam_toolbox
│   ├── diffbot_nav/                   导航
│       ├── config/nav2_params.yaml
│       ├── diffbot_nav/send_goals.py  单点导航量化测试
│       ├── launch/                    nav / nav_gui / nav_slam
│       ├── maps/room_map
│       └── worlds/mapping_quality.world
│   ├── diffbot_pathtrack/             路径平滑与纯跟踪（贝塞尔/B 样条 + 纯跟踪离线评估）
│   ├── latched_goal_shim/             DWA 终点闩锁与反向恢复控制器
│   └── pathtrack_nav2/                Nav2 纯跟踪插件与 B 样条平滑行为树
├── planner_bench/                     自编全局规划基准（A*/Dijkstra/RRT* + 结果图表）
├── experiments/                       按日期归档的实验驱动脚本与参数
│   └── 2026-12-15/
│       ├── nav2_pathtrack/            Nav2 闭环三组对照
│       └── amcl_longrange/            AMCL 长距离 40 轮对照
├── firmware/                          STM32 固件（硬件同学维护）
├── scripts/                           环境自检、依赖安装、编译
├── tools/                             模型分析工具
├── real_bringup/                      实车 bringup：雷达/IMU 驱动、udev、ros2_control 补丁与验证
│   ├── sllidar/                       sllidar_ros2 源码编译 + A2 launch
│   ├── imu/                           H30 mini 驱动骨架 + 三条 udev 规则
│   ├── ros2_control/                  URDF / 插件导出补丁 + 实车 controller launch
│   ├── params/                        实车参数副本（EKF 50 Hz、use_sim_time false）
│   └── validation/                    无硬件验证脚本（run_all.sh）
└── .gitignore / .gitattributes
```

---

## 开发路线（按导师任务书）

导师已下达正式任务书（`docs/任务书_导师版.docx`），9 项主要任务、四阶段进度。以该文件为准。

| 任务书条目 | 内容 | 状态 | 计划周次 |
|---|---|---|---|
| 1 | 系统建模：运动学、里程计模型、URDF 与 TF | ✅ 完成 | 1–2 |
| 2 | 环境感知与建图：**gmapping 或 cartographer** | ✅ Cartographer 为主、slam_toolbox 作对照；三场景与验收场景地图均已入库 | 3–4 |
| 3 | 多源里程计融合：EKF + 三类试验 | ✅ 完成，T1–T4 各 3 次有效样本（撞墙无效样本已归档） | 5–6 |
| 4 | 全局定位：AMCL + 参数影响分析 | ✅ 完成，240 次参数矩阵 + 40 轮长距离对照 | 7–8 |
| 5 | 全局规划：**自编 A\*、Dijkstra、RRT\*** | ✅ 完成，5 张地图 10 组起终点 × 10 次重复 | 9–12 |
| 6 | 局部规划：DWA 与 TEB，动静障碍对比 | ✅ 完成，DWA 与 TEB 均已接入，静态与动态障碍对比均已跑完 | 13–15 |
| 7 | **轨迹平滑（贝塞尔/B样条）+ 纯跟踪** | ✅ 完成，离线基准 + Nav2 闭环三组验证 | 17–18 |
| 8 | 仿真与实物验证：≥3 场景 ×10 次 | ✅ 仿真完成（3 场景 × 10 次，真值 25/30）；🔲 实物待硬件 | 19–21 |
| 9 | 撰写论文（正文 ≥1.5 万字） | 🔲 未开始 | 23–24 |

**与早期计划的关键差异**（重要）：

- 建图已由 slam_toolbox 切换为 **Cartographer**，slam_toolbox 保留作对照
- 全局规划已**自编完成** A\*/Dijkstra/RRT\*，不是配置现成插件
- 新增的**路径平滑**（贝塞尔/B 样条）与**纯跟踪控制**均已完成，并做了离线基准与 Nav2 闭环验证

详细周计划见 `docs/执行计划_按导师任务书.xlsx`。

---

## 六个已确认的坑

详见 [docs/技术规格书.md](docs/技术规格书.md) 第 5 章。摘要：

1. **轮距冲突**：模型 422.3 mm vs 固件 330 mm，转一圈偏 100°。必须实测标定。
2. **编码器分辨率**：固件取 1600，电机 27:1 实际可能 1188，尺度偏 26%。
3. **右轮关节轴**是 (0,−1,0)，左轮是 (0,1,0)，差速控制器需在硬件接口层取反。
4. **激光只到 335 mm**，看不到桌面以上，避障需补偿并在论文说明局限。
5. **EKF 位序**：15 个布尔位，vyaw 是第 12 位（不是第 15 位）。
6. **缺 base_footprint**，包是 catkin 需改 ament。

---

## 软硬件分工

| 角色 | 负责 |
|---|---|
| **软件（本仓库主要工作）** | ROS 2 节点、URDF、参数、标定脚本、实验、论文 |
| **硬件同学** | STM32 固件、电机驱动、接线、机械、电源急停 |

**边界规则**：不改固件逻辑；不用软件掩盖硬件问题；协议变更需双方确认；实车数据优先于仿真。

---

## 串口协议（不可单方面修改）

**指令**（上位机 → 下位机，115200 8N1）

```
V <v> <w>    线速度 m/s + 角速度 rad/s
S            立即停车
Z            编码器清零
P <kp> <ki> <kd>   在线改 PID
R            恢复默认
?            查询参数
```

**遥测帧**（下位机 → 上位机，50 Hz）

```
T,<ms>,<vL>,<vR>,<tgtL>,<tgtR>,<tickL>,<tickR>,<dutyL>,<dutyR>,<lost>
```

**断链保护**：500 ms 未收到 `V` 指令，固件自动停车。软件侧必须 ≥10 Hz 持续下发。

---

## 文档索引

| 文档 | 说明 |
|---|---|
| [docs/技术规格书.md](docs/技术规格书.md) | **接手必读**，含接口定义、六个坑、验收标准 |
| [docs/开题报告.docx](docs/开题报告.docx) | 毕设开题报告 |
| [docs/任务书.docx](docs/任务书.docx) | 学校任务书（已填写） |
| [docs/两个月执行计划.xlsx](docs/两个月执行计划.xlsx) | 60 天逐日逐时计划 |
| [docs/实验记录_2026-12-15_闭环跟踪对比与AMCL长距离对照.md](docs/实验记录_2026-12-15_闭环跟踪对比与AMCL长距离对照.md) | 今日实验：闭环跟踪三组对照与 AMCL 长距离 40 轮 |
| [docs/论文插图/README.md](docs/论文插图/README.md) | 论文插图成图（示意图 / 数据图 / 截图）与生成、抓屏脚本，按图号命名 |
| [docs/论文缺图清单.md](docs/论文缺图清单.md) | 论文待补图、数据来源与当前状态 |

---

## 常见故障速查

| 现象 | 最可能原因 | 处理 |
|---|---|---|
| 串口乱码 | 波特率或晶振 | 换波特率试，查 8 MHz 晶振 |
| 给占空比就复位 | 电池带不动电机 | 换电池或并电容 |
| 轮子转但编码器为 0 | A/B 相接错 | 对调 A/B，量编码器 VCC |
| 车自己停了 | 断链保护 | 检查是否 10 Hz 下发 `V` |
| 给正速度两轮反向 | 右轮轴方向 | 硬件接口层取反右轮 |
| 建图后墙是弯的 | 轮距不准 | 重标轮距，降速到 0.2 m/s |
| 定位跳变 / 瞬移 | TF 重复发布者 | 检查 `enable_odom_tf` |
| AMCL 定位失败 | 初始位姿错 | RViz 用 2D Pose Estimate 手动给 |
| 窄通道规划无解 | 膨胀半径过大 | 调小 `inflation_radius` |

---

## 许可

本项目为本科毕业设计，仅供学习参考。
