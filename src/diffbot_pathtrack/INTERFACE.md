# 路径平滑与纯跟踪：冻结接口（v1，2026-12-15）

本文件先于实现冻结。后续平滑算法、跟踪控制器、评估脚本只允许实现本契约，
不得改变输入/输出字段与指标口径；如确需变更，升版本号并在 `results/report.md` 记录差异。

## 1. 输入

唯一输入源是仓库内已入库的规划结果文件（只读，不修改）：

```
planner_bench/results/benchmark.json
```

对其中 `scenario_details[*].planners[planner]` 的数据约定：

| 字段 | 含义 | 本模块用法 |
| --- | --- | --- |
| `scenario_details[*].id` | 场景编号，如 `acc_A` | 结果主键 |
| `scenario_details[*].map` | 地图 yaml（相对仓库根） | 载入栅格、判定碰撞与净空 |
| `scenario_details[*].start/goal` | 吸附后的起终点（map 系，米） | 曲线端点锚定、跟踪终点判定 |
| `planners[planner].raw_path` | **离散栅格路径点**（S/E 点是 `Path.xy` 的原始输出） | **平滑器输入** |
| `planners[planner].path` | 仓库现有的 shortcut+Chaikin(2) 结果 | 仅作对照参考，不参与本模块指标 |
| `planners[planner].success` | 该算法是否成功 | 为 false 的跳过 |

- 坐标系：`map`，右手系，x 向右、y 向上，单位米，与 `map_server` 一致。
- 栅格语义复用 `planner_bench.grid_map.GridMap`（未知区域视为障碍，按
  `inflate_radius = 0.15 m` 膨胀），保证与规划阶段的安全判据一致。

## 2. 中间表示（平滑器与跟踪器共用）

```python
Path:
    xy:        np.ndarray (N, 2) float64   # map 系离散点，米
    frame_id:  str = "map"
    source:    str                          # 溯源标签，如 "Dijkstra:acc_A:raw"
    s:         np.ndarray (N,)              # 累计弧长，s[0] = 0
    heading:   np.ndarray (N,)              # 切向角，rad，[-pi, pi]
    curvature: np.ndarray (N,)              # 有符号曲率，1/m（左正右负）
```

附加约定：

- `s` 严格单调不减；重采样步长 `dense_step = 0.01 m`（评估与跟踪统一）。
- 端点必须与输入 `start/goal` 一致（误差 ≤ 1e-3 m，实测值写入结果）。
- 平滑器只改变几何形状，不改变端点、不改变路径拓扑（不自交、不跨越障碍）。

## 3. 平滑器协议

```python
SmoothingInput:
    scenario_id: str
    planner: str
    map_yaml: str
    raw_points: np.ndarray (M, 2)     # planner_bench 的 raw_path
    nodes: np.ndarray (K, 2)          # 共享预处理：视线捷径后的折线角点
    start: np.ndarray (2,)
    goal: np.ndarray (2,)

SmoothingOutput:
    method: str                       # "bezier" | "bspline"
    path: Path                        # 平滑后的稠密路径（dense_step 重采样）
    control_points: np.ndarray        # 贝塞尔控制点 / B 样条节点
    feasible: bool                    # 是否同时满足碰撞、曲率、偏离三项约束
    params: dict                      # 实际选中的内部参数（cut_ratio / s / k）
    message: str                      # 约束未通过时的原因
```

`nodes` 由调用方统一生成：先在膨胀栅格上做视线捷径（碰撞判定用 `dense_step`
细采样，避免 0.025 m 采样漏检格角擦碰），再合并间距小于 `min_node_spacing`
的碎段（合并后弦线若不可见则回退）。两种平滑器共享同一份输入，保证对比只体现
平滑算法差异。平滑器不得修改 `nodes`，也不得读取 `raw_points` 之外的规划器信息。

## 4. 跟踪器协议

```python
TrackingInput:
    reference: Path                   # 待跟踪路径（raw / nodes / 平滑后）
    initial_pose: np.ndarray (3,)     # [x, y, theta]，map 系
    label: str                        # "raw" | "nodes" | "bezier" | "bspline"
    offset: float                     # 初始横向偏移（米，左正右负）

TrackingOutput:
    success: bool                     # 终点位置误差 ≤ goal_tolerance
    t, x, y, theta: np.ndarray        # 等长时序，采样周期 dt
    v, omega: np.ndarray              # 实际车速/角速度（含执行器一阶滞后）
    e_y, e_theta: np.ndarray          # 相对参考路径的横向/航向误差
    stats: dict                       # 汇总指标，见 §6
```

控制器输出（内部）：`v_cmd`、`omega_cmd`，经一阶滞后后作为实际执行量。
采用差速运动学积分，不加噪声、不加定位漂移（离线理想定位），
初始位姿误差用固定横向偏移模拟，用于检验横向误差指标。

## 5. 约束参数（`config.yaml` 为唯一来源）

| 参数 | 值 | 来源/推导 |
| --- | --- | --- |
| `max_curvature` | 4.0 1/m | 由 `max_yaw_rate / max_speed = 1.2/0.25 = 4.8` 取 20% 余量 |
| `min_turning_radius` | 0.25 m | `1 / max_curvature` |
| `max_deviation` | 0.08 m | 相对输入折线的最大允许偏离（小于膨胀半径 0.15 m 的一半余量） |
| `min_node_spacing` | 0.50 m | 视线捷径后合并碎段的最小节点间距，避免角点曲率不可行 |
| `max_speed` | 0.25 m/s | 与 2026-12-14 DWA/TEB 实验整定的巡航上限一致 |
| `max_accel` / `max_decel` | 0.40 / 0.50 m/s² | 差速底盘低速工况经验值 |
| `max_yaw_rate` | 1.20 rad/s | 与 nav2 `rotational_acc_lim` 同量级 |
| `max_lateral_accel` | 0.60 m/s² | 弯道限速 `v ≤ sqrt(a_lat/κ)` |
| `footprint` | 0.44 × 0.44 m | `nav2_params.yaml` 矩形 footprint |
| `wheel_separation` | 0.4223 m | URDF 实测轮距（固件 0.330 未采用） |

平滑器内部候选参数（穷举后取“可行解中最大曲率最小”者）：

- 贝塞尔：角点切割比例 `cut_ratio ∈ {0.50, 0.45, …, 0.10}`；
- B 样条：平滑因子对应的逐点残差容忍 `δ ∈ {0, 0.01, …, 0.10} m`，端点权重 30；
  拟合前按 `bspline_control_step = 0.40 m` 沿折线加密控制点（保留全部角点），
  避免长短段悬殊导致的全局过冲。

## 6. 指标口径

### 6.1 平滑指标

| 指标 | 定义 |
| --- | --- |
| `length_m` | 路径欧氏长度 |
| `length_delta_pct` | 相对 `raw` 输入长度的变化百分比 |
| `curvature_sum_rad` | 与 planner_bench 完全一致：0.05 m 重采样后 Σ\|Δθ\| |
| `max_curvature_1_m` | 0.01 m 稠密采样上的 Menger 曲率最大值 |
| `c1_max_jump_deg` | 相邻 1 cm 采样点航向角差最大值（度），折点处不随采样加密而减小 |
| `c2_max_jump_1_m` | 相邻 1 cm 采样点曲率差最大值（1/m），C2 断点判据 |
| `deviation_mean/max_m` | 平滑路径到**平滑器输入折线 `nodes`** 的最近距离（约束值） |
| `deviation_raw_max_m` | 到 `raw_path` 的最近距离（全链路偏离，含捷径贡献） |
| `min_clearance_m` | 路径采样点到“膨胀后禁行区”/“原始占据格”的最小距离 |
| `endpoint_error_m` | 平滑路径端点到输入 start/goal 的最大偏差 |
| `feasible` | 无碰撞 ∧ 曲率 ≤ 4.0 ∧ 偏离 ≤ 0.08 |

C1/C2 判定阈值：C1 连续要求 `c1_max_jump_deg ≤ 5°/cm`（κ≤4 的圆弧约 2.3°/cm）；
C2 连续要求 `c2_max_jump_1_m ≤ 1.0 /(m·cm)`。

### 6.2 跟踪指标

| 指标 | 定义 |
| --- | --- |
| `e_y_rms_m` / `e_y_max_m` | 横向偏差（左正右负）的 RMS / 绝对值最大 |
| `straight_e_y_max_m` | 仅在参考曲率 \|κ\| < 0.1 且已走过 1.0 m 收敛段的采样点上统计的横向偏差最大值（对应硬指标 ≤0.10 m） |
| `e_theta_rms_deg` / `e_theta_max_deg` | 航向误差 RMS / 最大 |
| `v_mean_m_s` / `v_max_m_s` | 实际车速均值 / 峰值 |
| `time_s` | 从启动到停稳（终点 0.35 m 内且 v < 0.02 m/s）耗时 |
| `travel_m` | 实际行驶路程 |
| `final_pos_err_m` / `final_heading_err_deg` | 终点位置/朝向误差 |
| `success` | 停车位置误差 ≤ `goal_tolerance` (0.08 m) |

每个路径分别跟踪 `raw`、`nodes`、`bezier`、`bspline` 四种参考，
初始横向偏移取 `{-0.05, 0, +0.05} m` 三档，统计时全部并入并单独给出去偏结果。
控制器末段按 `v_target ≤ 0.04 m/s` 蠕行并在距终点 2.8 cm 时停车，
保证停车误差稳定在 3 cm 量级，不因制动曲线离散化冲过终点。
