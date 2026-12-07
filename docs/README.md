# 目录说明

> 最后一次更新：2026-12-07
> 重要变更：**导师下达了正式任务书（`任务书_导师版.docx`），技术要求与进度以该文件为准。**

## docs/ 文档

| 文件 | 说明 | 读者 |
|---|---|---|
| **任务书_导师版.docx** | ★ **导师下发的正式任务书**：9 项主要任务、四阶段进度、六项交付要求 | **最高优先级**，一切以它为准 |
| **技术规格书.md** | 技术规格：接口定义、模型参数、六个坑、故障速查 | 接手必读，可直接给 AI 模型 |
| 技术规格书.docx | 同上，Word 版 | 导师 / 评审 |
| **执行计划_按导师任务书.xlsx** | ★ **按导师任务书重排的 24 周计划**（2026.12–2027.05） | 自己用，每周对照 |
| 开题报告.docx | 毕设开题报告（**已按导师任务书重写**，含 9 项任务与技术方案） | 提交材料 |

## archive/ 已归档

旧任务书、旧执行计划、任务书草稿与学校工作计划统一移入 `archive/`，仅作历史与行政节点参考，不再作为技术依据。

| 文件 | 原用途 | 归档原因 |
|---|---|---|
| archive/任务书.docx | 早期 5 项任务版任务书 | 被导师版任务书取代 |
| archive/任务书_草稿版_已归档.docx | 早期自拟草稿（2026-11-26），写的是 slam_toolbox/NavFn | 被导师版任务书取代 |
| archive/两个月执行计划.xlsx | 早期 60 天冲刺计划 | 被 24 周执行计划取代 |
| archive/工作计划.docx | 学校工作计划表（教务节点：开题 12/10、中期 3/10、查重 4/10、评阅 4/25、答辩 5/15） | 仅保留行政时间约束，不作为技术依据 |

### 导师任务书的核心要求（摘要）

**设计目标**：围绕「定位—全局规划—局部规划—轨迹跟踪」四环节，实现完整导航算法链，
对经典算法开展**横向对比试验**，量化分析路径长度、计算耗时、平滑度、避障能力差异。

**9 项主要任务**：

| # | 任务 | 关键技术点 |
|---|---|---|
| 1 | 系统建模 | 运动学模型、里程计模型、四坐标系、URDF 与 TF |
| 2 | 环境感知与建图 | **gmapping 或 cartographer**、保存加载、膨胀与清理 |
| 3 | 多源里程计融合 | EKF 融合编码器与 IMU，**三类试验**（直线/旋转/复合） |
| 4 | 全局定位 | AMCL + **参数影响分析**（粒子数、观测模型、运动模型） |
| 5 | 全局路径规划 | **自编 A\*、Dijkstra、RRT\***，≥5 组起终点，四指标对比 |
| 6 | 局部路径规划 | DWA 与 TEB，静态与动态障碍，成功率与平滑性 |
| 7 | 轨迹平滑与跟踪 | **贝塞尔/B 样条** + **纯跟踪**，自适应前视，横向误差 ≤0.10 m |
| 8 | 仿真与实物验证 | Gazebo 全链路，≥3 场景 ×10 次 |
| 9 | 撰写论文 | 对比结论、**正文 ≥1.5 万字**、答辩 |

**六项交付物**：自编算法源码、对比数据集与脚本图表、仿真世界与实物配置、
算法选型建议报告、论文（≥1.5 万字）、答辩 PPT 与演示视频。

**⚠️ 与早期计划的关键差异**：
- 建图改为 **gmapping / cartographer**（原 slam_toolbox）
- 全局规划要求**自编** A*/Dijkstra/RRT*（原为配置 NavFn/Smac）
- 新增**路径平滑**（贝塞尔/B样条）与**纯跟踪控制**，原计划完全没有

## src/ ROS 2 工作空间

```
src/
├── diff_chassis/                 机器人描述包
│   ├── urdf/
│   │   ├── diff_chassis.urdf.xacro    ★ 主模型（参数化）
│   │   └── diff_chassis.orig.urdf     SolidWorks 原始导出（仅参考）
│   ├── meshes/                   6 个 STL 网格
│   ├── launch/                   display / gazebo
│   └── config/                   ros2_control.yaml、joint_names.yaml、display.rviz
├── diffbot_control/              底盘驱动（已完成）
│   ├── diffbot_system.cpp            Gazebo 硬件接口（右轮符号归一化）
│   └── diffbot_serial_system.cpp     实车串口接口（骨架，待实现）
├── diffbot_bringup/              顶层启动（已完成）
│   ├── bringup / mapping / localization launch
│   └── config/                   ekf.yaml、amcl.yaml、slam_toolbox.yaml
└── diffbot_nav/                  导航（已完成）
    ├── config/nav2_params.yaml       代价地图、规划器、控制器
    ├── diffbot_nav/send_goals.py     单点导航量化测试脚本
    ├── launch/                   nav / nav_gui / nav_slam
    ├── maps/room_map                 先验地图
    └── worlds/mapping_quality.world  仿真场景
```

### 已完成 / 待完成

| 模块 | 状态 |
|---|---|
| URDF 补全与 ament 迁移 | ✅ 完成 |
| ros2_control（Gazebo 接口） | ✅ 完成 |
| ros2_control（实车串口） | 🔲 骨架，待实现 |
| EKF 融合 | ✅ 完成（三类试验待补） |
| 建图 | ⚠️ 用 slam_toolbox，**任务书要求 gmapping/cartographer** |
| AMCL 定位 | ✅ 完成（参数影响分析待补） |
| Nav2 导航 + 代价地图 | ✅ 完成 |
| 单点导航量化测试 | ✅ 完成（send_goals.py） |
| 自编 A*/Dijkstra/RRT* | 🔲 **未开始**（任务书核心要求） |
| DWA / TEB 对比 | ⚠️ 现用 Regulated Pure Pursuit，需改 |
| 路径平滑（贝塞尔/B样条） | 🔲 **未开始** |
| 纯跟踪控制器 | 🔲 **未开始** |
| 实物标定与实验 | 🔲 未开始 |

## firmware/ STM32 固件

硬件同学维护。软件侧只需知道：

- `Inc/board.h` —— 关键参数（轮径、轮距、CPR、PID、限幅）
- `Src/protocol.c` —— 串口协议实现
- `README.md` —— **接线表、四步上电自检、标定方法、PID 整定**

| 项目 | 方法 | 判据 |
|---|---|---|
| CPR | 手转 10 圈数脉冲 | `COUNTS_PER_OUT_REV = N/10` |
| 轮径 | 走 2 m 记脉冲差 | 与卷尺实测对比 |
| 轮距 | 原地转整圈计时 | 理论 12.57 s（2π/0.5） |

## scripts/ 脚本

| 文件 | 用途 |
|---|---|
| `check_env.sh` | 环境自检：ROS 2 / Gazebo / Nav2 / 构建工具 |
| `install_deps.sh` | 一键装齐导航与仿真依赖 |
| `build.sh` | 编译工作空间（强制 Release） |

## tools/ 工具

| 文件 | 用途 |
|---|---|
| `analyze_model.py` | 解析 STL 网格，提取包围盒、质量、惯量 |

---

## 工作流建议

```bash
# 1. 环境自检
bash scripts/check_env.sh

# 2. 编译
bash scripts/build.sh && source install/setup.bash

# 3. 看模型
ros2 launch diff_chassis_description display.launch.py

# 4. 跑仿真 + 建图
ros2 launch diffbot_nav nav_slam.launch.py

# 5. 单点导航量化测试
ros2 run diffbot_nav send_goals
```

## 按任务书，下一步要做什么

| 优先级 | 缺什么 | 对应任务书 | 计划周次 |
|---|---|---|---|
| **P0** | 自编 Dijkstra / A* / RRT* 三个规划器 | 任务 5 | 第 9–12 周 |
| **P0** | 路径平滑（贝塞尔 / B 样条） | 任务 7 | 第 17 周 |
| **P0** | 纯跟踪控制器（自适应前视） | 任务 7 | 第 18 周 |
| **P1** | 建图换 gmapping 或 cartographer | 任务 2 | 第 3–4 周 |
| **P1** | DWA / TEB 静态+动态障碍对比 | 任务 6 | 第 13–15 周 |
| **P1** | AMCL 参数影响分析 | 任务 4 | 第 8 周 |
| **P2** | EKF 三类对比试验（直线/旋转/复合） | 任务 3 | 第 6 周 |
| **P2** | 实车串口接口实现 | — | 第 21 周 |
| **P2** | 实物标定与三场景实验 | 任务 8 | 第 21 周 |
| **P3** | 算法选型建议报告 | 交付物 4 | 第 22 周 |
| **P3** | 论文（≥1.5 万字）+ PPT + 视频 | 任务 9 | 第 23–24 周 |

计划详见 `docs/执行计划_按导师任务书.xlsx`。
