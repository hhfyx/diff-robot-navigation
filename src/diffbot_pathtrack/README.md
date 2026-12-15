# diffbot_pathtrack

任务 7 的离线评估工具：把 `planner_bench` 已入库的离散栅格路径做**三次贝塞尔 /
三次 B 样条平滑**，再用**自适应前视纯跟踪（pure pursuit）**做跟踪仿真，输出
平滑前后对比指标与跟踪误差指标（CSV / JSON / 图）。

纯 Python 离线实现，不启动 Gazebo、不依赖 ROS 运行时；**只读**
`planner_bench/results/benchmark.json` 与地图，不修改规划器源码、已入库结果、
nav2 参数与 launch。

## 目录结构

```
src/diffbot_pathtrack/
├── INTERFACE.md                 # 冻结的路径接口、约束参数与指标口径（先于实现冻结）
├── config/pathtrack.yaml        # 约束与控制器参数（唯一来源）
├── diffbot_pathtrack/
│   ├── geometry.py              # 弧长重采样、Menger 曲率、净空、偏离
│   ├── interfaces.py            # 冻结接口的数据类与校验
│   ├── smoothers.py             # 视线捷径预处理 + 贝塞尔 / B 样条 + 候选搜索
│   ├── pure_pursuit.py          # 纯跟踪控制器与差速运动学仿真
│   ├── evaluate.py              # 指标汇总、CSV / JSON / 报告
│   ├── plotting.py              # 路径对比、曲率剖面、跟踪误差图
│   └── cli.py                   # 一键复现主流程
├── run_smoothing_tracking.py    # 源码运行入口（对应 planner_bench/run_benchmark.py）
└── results/                     # 入库的结果数据与图（同 planner_bench/results 的组织方式）
    ├── smoothing_metrics.csv    # 30 条路径 × 4 阶段 = 120 行
    ├── tracking_metrics.csv     # 30 条路径 × 4 参考 × 3 偏移 = 360 行
    ├── summary.json             # 聚合指标 + 输入指纹 + 参数快照
    ├── report.md                # 中文结论与表格
    └── figures/                 # 16 张 PNG
```

## 运行

```bash
# 依赖（ROS 2 Humble 环境）：numpy / scipy / matplotlib / PyYAML / Pillow
cd diff-robot-navigation
colcon build --packages-select diffbot_pathtrack

# 一键复现（约 20 s，读 benchmark.json，重写 results/）
python3 src/diffbot_pathtrack/run_smoothing_tracking.py
# 或安装后
source install/setup.bash && ros2 run diffbot_pathtrack smoothing_tracking_bench
```

常用参数：`--scenarios acc_A rest_A` 只跑指定场景，`--no-figures` 跳过绘图，
`--out/--figdir` 改输出目录。

## 输入与约束

- 输入：`planner_bench/results/benchmark.json` 中 10 组起终点 × 3 种规划器
  （Dijkstra / A* / RRT*）的 `raw_path`，共 30 条路径、5 张地图。
- 共享预处理：膨胀栅格（0.15 m）上的视线捷径（0.01 m 细采样复检）+ 合并
  0.5 m 内的碎段，两种平滑器使用同一份输入。
- 约束：最大曲率 4.0 1/m（最小转弯半径 0.25 m）、相对输入折线最大偏离 0.08 m、
  膨胀栅格内无碰撞；候选参数穷举后取可行解中最大曲率最小者。
- 跟踪：`Ld = clip(0.30 + 1.20·v, 0.30, 0.90)` 再按 `1/(1+0.60·|κ|)` 收紧；
  0.25 m/s 巡航、0.40/0.50 m/s² 加/减速、1.2 rad/s 偏航角速度上限，含执行器
  一阶滞后；初始横向偏移取 −0.05 / 0 / +0.05 m 三档。

详细口径见 [INTERFACE.md](INTERFACE.md)。

## 结果摘要（30 条路径等权，指标为中位数或均值）

| 阶段 | 可行率 | 长度变化 | 曲率变化总和 / rad | 最大曲率 / (1/m) | C2 跳变 / (1/(m·cm)) |
| --- | --- | --- | --- | --- | --- |
| 原始栅格路径 | 4/30 | −0.03% | 6.851 | 71.93 | 71.46 |
| 视线捷径 | 9/30 | −2.69% | 1.281 | 47.49 | 46.81 |
| 三次贝塞尔 | 17/30 | −2.86% | 1.281 | 2.816 | 0.609 |
| 三次 B 样条 | 22/30 | −2.81% | 1.645 | 0.892 | 0.031 |

纯跟踪（360 次仿真，成功率 100%，终点误差约 3 cm）：

| 参考路径 | 横向偏差 RMS / m | 横向偏差 P90 max / m | 直线段 ≤0.10 m 达标率 |
| --- | --- | --- | --- |
| 原始栅格路径 | 0.0314 | 0.2149 | 54.4% |
| 视线捷径 | 0.0174 | 0.1287 | 81.1% |
| 三次贝塞尔 | 0.0159 | 0.1119 | 95.6% |
| 三次 B 样条 | 0.0106 | 0.0507 | 100% |

结论与失败分析见 [results/report.md](results/report.md)；
路径叠加、曲率剖面与跟踪误差图见 `results/figures/`。

## 已知限制

- 贝塞尔与 B 样条的不可行解（13/30、8/30）全部由“贴障折线 + 3~14 cm 碎段”导致：
  原始路径最小净空仅 0.082 m、紧贴 0.15 m 膨胀边界，平滑会把角点推向障碍。
  这正是任务书要求“平滑后必须重新做碰撞检测”的原因，结果中已按碰撞 / 曲率 /
  偏离分项统计。
- 跟踪仿真为理想定位、无噪声的确定性差速运动学模型，横向误差只反映控制律与
  参考路径几何，不含定位噪声与轮地滑移。
- `results/` 为本次实验的固化数据，重新运行会按当前 `benchmark.json` 覆盖。
