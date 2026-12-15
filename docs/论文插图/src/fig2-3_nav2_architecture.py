#!/usr/bin/env python3
"""图2-3 Nav2 导航系统架构与节点关系分层框图（2.7 / 3.1.2）。

节点清单与插件、话题取自仓库：
    src/diffbot_nav/launch/nav.launch.py
    src/diffbot_nav/config/nav2_params.yaml
    src/diffbot_bringup/launch/bringup.launch.py（EKF、底盘）
层级自下而上为：感知与执行 -> 状态估计 -> 定位与地图 -> 规划与行为 -> 行为决策。
"""
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

from _style import EDGE, TITLE, DETAIL, ACCENT, GRAY, savefig

W, H = 6.30, 7.40
X0, X1 = 0.95, 6.22          # 节点框可用横向范围

BANDS = [
    ("行为决策层", 6.42, 7.16),
    ("规划与行为层", 5.39, 6.13),
    ("控制与执行层", 4.36, 5.10),
    ("定位与地图层", 3.33, 4.07),
    ("状态估计层", 2.30, 3.04),
    ("感知与执行层", 1.27, 2.01),
]

fig = plt.figure(figsize=(W, H), facecolor="white")
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.set_aspect("equal")
ax.axis("off")

for name, y0, y1 in BANDS:
    ax.add_patch(plt.Rectangle((0.10, y0 - 0.06), W - 0.20, y1 - y0 + 0.12,
                               facecolor="#F4F7FB", edgecolor="none", zorder=1))
    ax.add_patch(plt.Rectangle((0.10, y0 - 0.06), 0.055, y1 - y0 + 0.12,
                               facecolor="#9DB3CE", edgecolor="none", zorder=1))
    ax.text(0.22, (y0 + y1) / 2, name, fontsize=8.3, color="#33507A",
            fontweight="bold", va="center", ha="left", zorder=2)


def box(x0, x1, y0, y1, title, lines=(), dashed=False, fill="#FFFFFF",
        tsize=8.5, dsize=7.1, tcolor=TITLE):
    ax.add_patch(FancyBboxPatch(
        (x0, y0), x1 - x0, y1 - y0,
        boxstyle="round,pad=0,rounding_size=0.07",
        linewidth=0.9, edgecolor=EDGE if not dashed else "#9AA7B8",
        facecolor=fill, linestyle=(0, (4, 2)) if dashed else "solid", zorder=3))
    ax.text(x0 + 0.09, y1 - 0.19, title, fontsize=tsize, color=tcolor,
            fontweight="bold", va="center", ha="left", zorder=4)
    for i, ln in enumerate(lines):
        ax.text(x0 + 0.09, y1 - 0.40 - i * 0.165, ln, fontsize=dsize,
                color=DETAIL, va="center", ha="left", zorder=4)


def arrow(p, q, color=EDGE, style="-|>", lw=1.0, ls="solid", rad=0.0, ms=10):
    ax.add_patch(FancyArrowPatch(
        p, q, arrowstyle=style, mutation_scale=ms, linewidth=lw, color=color,
        linestyle=ls, connectionstyle=f"arc3,rad={rad}", zorder=5,
        shrinkA=1.5, shrinkB=1.5))


# ---------------- 节点 ----------------
box(1.30, 5.90, 6.42, 7.16, "bt_navigator（行为树导航）",
    ["NavigateToPose · 1 Hz 重规划 · 失败触发恢复子树",
     "Action：ComputePathToPose / SmoothPath / FollowPath / Spin / BackUp / Wait"])

box(X0, 2.20, 5.39, 6.13, "planner_server",
    ["NavFn 全局规划（A*）", "global_costmap"], tsize=8.0)
box(2.29, 3.54, 5.39, 6.13, "smoother_server",
    ["SimpleSmoother", "路径平滑"], tsize=7.9)
box(3.63, 4.88, 5.39, 6.13, "controller_server",
    ["20 Hz · RPP / pathtrack", "local_costmap"], tsize=7.4)
box(4.97, 6.22, 5.39, 6.13, "behavior_server",
    ["Spin / BackUp", "DriveOnHeading / Wait"], tsize=7.6)

box(X0, 3.20, 4.36, 5.10, "差速底盘（diff_drive_controller）",
    ["订阅 /cmd_vel，下发左右轮速", "发布 /wheel/odom、/joint_states"])
box(3.70, X1, 4.36, 5.10, "velocity_smoother",
    ["线速度 0.30 m/s、角速度 0.5 rad/s", "加速度 1.0 / 减速度 2.0 m/s²"])

box(X0, 3.30, 3.33, 4.07, "map_server",
    ["静态栅格地图（0.05 m/格）", "发布 /map（Transient Local）"])
box(3.60, X1, 3.33, 4.07, "amcl",
    ["激光定位 · 订阅 /scan、/map", "发布 TF：map → odom"])

box(X0, 4.40, 2.30, 3.04, "ekf_filter_node（robot_localization）",
    ["融合 /wheel/odom 与 /imu/data", "发布 /odometry/filtered、TF：odom → base_footprint"])

box(X0, 2.55, 1.27, 2.01, "轮式编码器", ["/wheel/odom 50 Hz"])
box(2.75, 4.15, 1.27, 2.01, "IMU（H30 mini）", ["/imu/data 100 Hz"])
box(4.45, X1, 1.27, 2.01, "RPLIDAR A2 激光雷达", ["/scan · 12 m / 10 Hz"])

# ---------------- 调用与话题关系 ----------------
for x in (1.58, 2.92, 4.26, 5.60):          # bt_navigator -> 四类服务器
    arrow((x, 6.42), (x, 6.13))

arrow((4.26, 5.39), (4.60, 5.10))            # controller -> velocity_smoother
arrow((5.60, 5.39), (5.60, 5.10))            # behavior   -> velocity_smoother
ax.text(4.72, 5.24, "/cmd_vel_nav", fontsize=6.8, color=DETAIL,
        va="center", ha="left", zorder=6)

arrow((3.70, 4.73), (3.22, 4.73))            # velocity_smoother -> 底盘
ax.text(3.46, 4.55, "/cmd_vel", fontsize=6.8, color=DETAIL,
        va="center", ha="center", zorder=6)

arrow((3.30, 3.70), (3.60, 3.70))            # map_server -> amcl
ax.text(3.45, 3.80, "/map", fontsize=6.8, color=DETAIL,
        va="center", ha="center", zorder=6)

arrow((5.35, 2.01), (5.35, 3.33))            # 雷达 -> amcl
ax.text(5.44, 2.62, "/scan", fontsize=6.8, color=DETAIL,
        va="center", ha="left", zorder=6)

arrow((1.75, 2.01), (1.75, 2.30))            # 编码器 -> EKF
arrow((3.45, 2.01), (3.45, 2.30))            # IMU   -> EKF
arrow((4.35, 3.04), (4.44, 3.33))            # EKF   -> amcl
ax.text(4.24, 3.18, "/odometry/filtered", fontsize=6.8, color=DETAIL,
        va="center", ha="right", zorder=6)

# ---------------- 说明 ----------------
notes = ("说明：实线箭头为 Action 调用或话题数据流。lifecycle_manager（×2）分别管理定位组"
         "（map_server、amcl）\n与导航组的节点上下电。global_costmap = 静态层+障碍层+膨胀层，"
         "local_costmap = 障碍层+膨胀层（4 m 滚动窗口）。\nTF 铁律：map→odom 由 amcl 独占发布，"
         "odom→base_footprint 由 EKF 独占发布。")
ax.text(X0, 0.98, notes, fontsize=6.9, color="#6B7A90", va="top", ha="left",
        linespacing=1.65)

savefig(fig, "fig2-3_nav2_architecture")
print("ok")
