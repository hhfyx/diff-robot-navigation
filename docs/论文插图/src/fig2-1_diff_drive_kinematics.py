#!/usr/bin/env python3
"""图2-1 两轮差速机器人运动学模型示意图（2.1 节）。

几何参数取自仓库 URDF（diff_chassis.urdf.xacro）：
    轮距 L = 0.4223 m，驱动轮半径 r = 0.063 m，车体 0.440 x 0.418 m
符号与正文式（2-1）~（2-5）一致：v、ω、v_L、v_R、L、R、θ。
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch

from _style import EDGE, DETAIL, ACCENT, savefig

L = 0.4223          # 轮距 (m)
R_WHEEL = 0.063     # 驱动轮半径 (m)
BODY_L, BODY_W = 0.440, 0.418

TH = np.deg2rad(28.0)
C = np.array([1.30, 0.95])
E = np.array([np.cos(TH), np.sin(TH)])      # x_b 方向
N = np.array([-np.sin(TH), np.cos(TH)])     # y_b 方向（左）
R_TURN = 1.20                               # 转弯半径示意值 (m)

DARK = "#1F3864"
GRAY = "#8C99A8"


def P(x_b, y_b):
    """机器人坐标系 -> 世界坐标"""
    return C + x_b * E + y_b * N


fig = plt.figure(figsize=(6.35, 5.62), facecolor="white")
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(-0.40, 3.10)
ax.set_ylim(-0.55, 2.55)
ax.set_aspect("equal")
ax.axis("off")


def rect(cx, cy, lx, ly, **kw):
    pts = [P(cx - lx / 2, cy - ly / 2), P(cx + lx / 2, cy - ly / 2),
           P(cx + lx / 2, cy + ly / 2), P(cx - lx / 2, cy + ly / 2)]
    ax.add_patch(plt.Polygon(pts, closed=True, **kw))


# ---------------- 世界坐标系 ----------------
ax.annotate("", xy=(0.60, 0), xytext=(0, 0),
            arrowprops=dict(arrowstyle="-|>", color=DARK, lw=1.1, mutation_scale=10))
ax.annotate("", xy=(0, 0.52), xytext=(0, 0),
            arrowprops=dict(arrowstyle="-|>", color=DARK, lw=1.1, mutation_scale=10))
ax.text(0.63, -0.01, "$X_W$", fontsize=10, color=DARK, va="top", ha="left")
ax.text(-0.02, 0.55, "$Y_W$", fontsize=10, color=DARK, va="bottom", ha="center")
ax.plot([0], [0], "o", ms=3.2, color=DARK)
ax.plot([0, 0.74 * np.cos(TH)], [0, 0.74 * np.sin(TH)],
        ls=(0, (5, 3)), lw=0.8, color=GRAY, zorder=1)
ax.add_patch(FancyArrowPatch(
    (0.33, 0), (0.33 * np.cos(TH), 0.33 * np.sin(TH)),
    connectionstyle="arc3,rad=0.28", arrowstyle="-|>", mutation_scale=8,
    lw=0.8, color=GRAY, zorder=2))
ax.text(0.365, 0.11, r"$\theta$", fontsize=11, color=DARK)

# ---------------- 车体与驱动轮 ----------------
rect(0, 0, BODY_L, BODY_W, facecolor="#E8EDF4", edgecolor=DARK, lw=1.1, zorder=3)
for yy in (+L / 2, -L / 2):
    rect(0, yy, 2 * R_WHEEL, 0.0455, facecolor="#5B6B80", edgecolor=DARK,
         lw=0.9, zorder=4)

# ---------------- 轮轴线、轮距 L、转弯半径 R ----------------
icr = P(0, R_TURN)
ax.plot([P(0, -0.26)[0], icr[0]], [P(0, -0.26)[1], icr[1]],
        ls=(0, (4, 3)), lw=0.9, color=GRAY, zorder=2)

Xd = -0.30                                 # 尺寸线所在 x_b
ax.plot([P(Xd, +L / 2)[0], P(Xd, -L / 2)[0]],
        [P(Xd, +L / 2)[1], P(Xd, -L / 2)[1]], lw=0.6, color=DARK, zorder=5)
for yy in (+L / 2, -L / 2):                # 尺寸界线
    a, b = P(0.0, yy), P(Xd - 0.03, yy)
    ax.plot([a[0], b[0]], [a[1], b[1]], lw=0.7, color=DARK, zorder=5)
ax.add_patch(FancyArrowPatch(P(Xd, +L / 2), P(Xd, -L / 2), arrowstyle="<|-|>",
                             mutation_scale=9, lw=0.9, color=DARK, zorder=5))
ax.text(*(P(Xd - 0.10, 0.0)), "L = 0.4223 m", fontsize=8.8, color=DARK,
        rotation=-62, rotation_mode="anchor", va="center", ha="center",
        zorder=6,
        bbox=dict(boxstyle="round,pad=0.08", fc="white", ec="none", alpha=0.95))

ax.text(*(P(0.0, 0.86)), r"$R=\dfrac{v}{\omega}$", fontsize=10, color=DARK,
        rotation=28, va="center", ha="center", zorder=6,
        bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.95))

# 瞬时旋转中心
ax.add_patch(Circle(icr, 0.042, facecolor="white", edgecolor=ACCENT, lw=1.1,
                    zorder=6))
ax.plot([icr[0]], [icr[1]], "+", ms=7, color=ACCENT, mew=1.2, zorder=7)
ax.annotate("瞬时旋转中心 ICR", xy=(icr[0] - 0.03, icr[1] + 0.02),
            xytext=(-0.36, 2.28), fontsize=8.6, color=ACCENT,
            va="center", ha="left",
            arrowprops=dict(arrowstyle="-", color=ACCENT, lw=0.7))

# ---------------- 速度矢量 ----------------
def vel(y_b, length, label, dy):
    start = P(0.0, y_b)
    end = start + length * E
    ax.annotate("", xy=end, xytext=start,
                arrowprops=dict(arrowstyle="-|>", color=ACCENT, lw=1.5,
                                mutation_scale=12, zorder=6))
    mid = start + (length * 0.55) * E - dy * N
    ax.text(mid[0], mid[1], label, fontsize=10, color=ACCENT,
            va="center", ha="center", zorder=7)


vel(+L / 2, 0.50, "$v_L$", -0.10)
vel(-L / 2, 0.68, "$v_R$", 0.11)
vel(0.0, 0.88, "$v$", -0.13)

# 角速度 ω（绕车体中心的逆时针弧形箭头）
r_w = 0.115
angs = np.linspace(np.deg2rad(150), np.deg2rad(252), 60)
pts = np.array([P(r_w * np.cos(a), r_w * np.sin(a)) for a in angs])
ax.plot(pts[:, 0], pts[:, 1], lw=1.1, color=DARK, zorder=5,
        solid_capstyle="round")
ax.annotate("", xy=tuple(pts[-1]), xytext=tuple(pts[-5]),
            arrowprops=dict(arrowstyle="-|>", color=DARK, lw=1.1,
                            mutation_scale=10, zorder=5))
ax.text(*(P(-0.13, 0.13)), r"$\omega$", fontsize=11, color=DARK,
        va="center", ha="center", zorder=7,
        bbox=dict(boxstyle="round,pad=0.06", fc="white", ec="none", alpha=0.85))

# ---------------- 机器人坐标系 ----------------
c0 = P(0, 0)
ax.plot([c0[0], c0[0] + 1.02 * E[0]], [c0[1], c0[1] + 1.02 * E[1]],
        ls=(0, (2.2, 2.2)), lw=0.9, color=DARK, zorder=2)
ax.text(*(c0 + 1.08 * E + 0.05 * N), "$x_b$", fontsize=10, color=DARK,
        va="center", ha="center")
ax.plot([c0[0], c0[0] + 0.60 * N[0]], [c0[1], c0[1] + 0.60 * N[1]],
        ls=(0, (2.2, 2.2)), lw=0.9, color=DARK, zorder=2)
ax.text(*(c0 + 0.64 * N + 0.09 * E), "$y_b$", fontsize=10, color=DARK,
        va="center", ha="center")
ax.plot([c0[0]], [c0[1]], "o", ms=4, color=DARK, zorder=6)
ax.text(*(c0 + 0.10 * E - 0.13 * N), "$O_b$", fontsize=9.5, color=DARK,
        va="center", ha="center", zorder=7)

# ---------------- 运动学公式 ----------------
eqs = ("$v=\\dfrac{v_L+v_R}{2}$\n"
       "$\\omega=\\dfrac{v_R-v_L}{L}$\n"
       "$R=\\dfrac{v}{\\omega}=\\dfrac{L\\,(v_L+v_R)}{2\\,(v_R-v_L)}$\n"
       "$\\dot{x}=v\\cos\\theta,\\ \\ \\dot{y}=v\\sin\\theta,\\ \\ "
       "\\dot{\\theta}=\\omega$")
txt = ax.text(1.72, 2.44, eqs, fontsize=9.8, color=DARK, ha="left", va="top",
              linespacing=1.75, zorder=8,
              bbox=dict(boxstyle="round,pad=0.38", fc="#F7F9FC", ec=EDGE, lw=0.8))
fig.canvas.draw()
bb = txt.get_window_extent().transformed(ax.transData.inverted())
print("eqs bbox:", np.round(bb.extents, 3))

ax.text(2.95, -0.46, "轮距 L = 0.4223 m，驱动轮半径 r = 0.063 m（轮径 0.126 m），"
                     "取值与 URDF 一致",
        fontsize=8.2, color=GRAY, ha="right", va="center")

savefig(fig, "fig2-1_diff_drive_kinematics")
print("ok")
