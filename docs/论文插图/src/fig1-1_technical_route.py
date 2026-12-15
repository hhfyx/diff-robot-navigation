#!/usr/bin/env python3
"""图1-1 论文技术路线流程图（1.3 主要研究内容）。

输出：fig1-1_technical_route.{pdf,svg,png}（白底、矢量、PNG 600 dpi）
依赖：matplotlib + 思源黑体 SC（见 _style.py）
"""
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

from _style import EDGE, TITLE, DETAIL, CHAP, ACCENT, savefig

W, H = 5.78, 7.9
BOX_X0, BOX_X1 = 1.00, 4.75
BOX_H, GAP = 0.72, 0.22
TOP = 7.55

stages = [
    ("第2章", "理论建模与坐标系",
     "差速运动学模型 · 坐标变换与 TF 树 · 栅格地图与代价地图"),
    ("第3章", "仿真平台搭建",
     "URDF/xacro 建模 · Gazebo 场景与传感器 · ros2_control 驱动"),
    ("第3章", "建图与定位",
     "slam_toolbox 栅格建图 · EKF 轮速+IMU 融合 · AMCL 激光定位"),
    ("第4章", "全局路径规划",
     "Dijkstra / A* / RRT* 基准对比 · 最优性与搜索效率评估"),
    ("第5章", "局部规划与避障",
     "DWA(DWB) / TEB 对比 · 终点闩锁与反向恢复策略"),
    ("第5章", "轨迹平滑与跟踪",
     "视线捷径 · 贝塞尔 / B 样条 · 自适应前视纯跟踪"),
    ("第6章", "多场景闭环验证",
     "验收 / 餐厅 / 酒店 / 教室 · 批量导航与指标统计"),
    ("第6章", "实车接入",
     "串口通信节点 · 硬件接口插件 · 轮距与轮径标定"),
]

fig = plt.figure(figsize=(W, H), facecolor="white")
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.set_aspect("equal")
ax.axis("off")

centers = []
for i, (chap, title, detail) in enumerate(stages):
    y1 = TOP - i * (BOX_H + GAP)
    y0 = y1 - BOX_H
    ax.add_patch(FancyBboxPatch(
        (BOX_X0, y0), BOX_X1 - BOX_X0, BOX_H,
        boxstyle="round,pad=0,rounding_size=0.09",
        linewidth=1.0, edgecolor=EDGE, facecolor="#F4F7FC", zorder=3))
    ax.add_patch(FancyBboxPatch(
        (BOX_X0 + 0.03, y0 + 0.11), 0.055, BOX_H - 0.22,
        boxstyle="round,pad=0,rounding_size=0.025",
        linewidth=0, facecolor=EDGE, zorder=4))
    ax.text(BOX_X0 + 0.21, y1 - 0.20, title, fontsize=10.5, color=TITLE,
            fontweight="bold", va="center", ha="left", zorder=5)
    ax.text(BOX_X0 + 0.21, y0 + 0.17, detail, fontsize=8.2, color=DETAIL,
            va="center", ha="left", zorder=5)
    ax.text(BOX_X0 - 0.10, (y0 + y1) / 2, chap, fontsize=8.8, color=CHAP,
            va="center", ha="right", zorder=5)
    centers.append((y0 + y1) / 2)

    if i < len(stages) - 1:
        ax.add_patch(FancyArrowPatch(
            ((BOX_X0 + BOX_X1) / 2, y0 + 0.005),
            ((BOX_X0 + BOX_X1) / 2, y0 - GAP + 0.005),
            arrowstyle="-|>", mutation_scale=11, linewidth=1.1,
            color=EDGE, zorder=2))

# 迭代反馈回路：多场景验证 -> 局部规划
y_from, y_to = centers[6], centers[4]
ax.plot([BOX_X1, 5.18], [y_from, y_from], color=ACCENT, lw=1.0,
        ls=(0, (4, 2.5)), zorder=2)
ax.plot([5.18, 5.18], [y_from, y_to], color=ACCENT, lw=1.0,
        ls=(0, (4, 2.5)), zorder=2)
ax.add_patch(FancyArrowPatch(
    (5.18, y_to), (BOX_X1 - 0.005, y_to), arrowstyle="-|>", mutation_scale=10,
    linewidth=1.0, color=ACCENT, linestyle=(0, (4, 2.5)), zorder=2))
ax.text(5.32, (y_from + y_to) / 2, "失败样本回溯 · 参数迭代", fontsize=7.6,
        color=ACCENT, rotation=90, va="center", ha="center")

savefig(fig, "fig1-1_technical_route")
print("ok")
