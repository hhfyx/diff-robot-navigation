#!/usr/bin/env python3
"""图6-3：真值轨迹与 AMCL 估计轨迹对比（教室 / 餐厅未达终点轮次）。

数据：2026-12-14/batch_scene/outputs/false_success_*_trajectory.csv（只读）
      场景几何：src/diffbot_nav/scenes/*/geometry.json
说明：1) 每轮开头约 10 s 是换轮瞬移后的 AMCL 重定位过渡段，图中剔除前 20 s；
      2) AMCL 单步跳变 >1.5 m 处断开连线，避免把位姿跳变画成轨迹。
输出：2026-12-15/figs/fig6_3_false_success_traj.{png,pdf}
"""
import csv
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib.pyplot as plt
import figstyle

PKG = "/home/hhf/bishe/diff-robot-navigation/src/diffbot_nav"
DATA = "/home/hhf/bishe/2026-12-14/batch_scene/outputs"
OUT = "/home/hhf/bishe/2026-12-15/figs"
CUT_S = 20.0     # 剔除换轮瞬移后的重定位过渡段
JUMP_M = 1.5     # AMCL 单步跳变阈值

MAPS = {
    "classroom": (os.path.join(PKG, "scenes", "classroom", "map", "classroom.pgm"),
                  os.path.join(PKG, "scenes", "classroom", "map", "classroom.yaml")),
    "restaurant": (os.path.join(PKG, "scenes", "restaurant", "map", "restaurant.pgm"),
                   os.path.join(PKG, "scenes", "restaurant", "map", "restaurant.yaml")),
}

PANELS = [
    ("classroom_run6", "classroom",
     "（a）教室 run6：AMCL 最大偏差 67.3 m，导航失败"),
    ("classroom_run3", "classroom",
     "（b）教室 run3：假成功，终点偏差 1.77 m"),
    ("restaurant_run9", "restaurant",
     "（c）餐厅 run9：假成功，终点偏差 1.75 m"),
]

CURVES = [
    ("classroom_run3", "教室 run3（假成功）", "#1f4e79", 1.3),
    ("classroom_run5", "教室 run5（失败）", "#5b9bd5", 1.2),
    ("classroom_run6", "教室 run6（失败，严重发散）", "#d1495b", 2.0),
    ("classroom_run8", "教室 run8（假成功）", "#8faadc", 1.2),
    ("restaurant_run9", "餐厅 run9（假成功）", "#e08a1e", 1.4),
]

# 终点偏差标注位置（避免压在桌椅上）
LABEL_POS = {
    "classroom_run3": (2.55, -1.45),
    "restaurant_run9": (3.30, 4.35),
}


def read_pgm(path):
    data = open(path, "rb").read()
    toks, i = [], 0
    while len(toks) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        toks.append(data[i:j])
        i = j
    i += 1
    w, h = int(toks[1]), int(toks[2])
    return np.frombuffer(data[i:], dtype=np.uint8)[:w * h].reshape(h, w)


def load_yaml(path):
    meta = {}
    for line in open(path, encoding="utf-8"):
        if ":" in line and not line.strip().startswith("#"):
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip()
    return meta


def load_rows(stem):
    rows = list(csv.DictReader(open(os.path.join(
        DATA, "false_success_%s_trajectory.csv" % stem))))
    t = np.array([float(r["t"]) for r in rows])
    truth = np.array([[float(r["truth_x"]), float(r["truth_y"])] for r in rows])
    amcl = np.array([[float(r["amcl_x"]), float(r["amcl_y"])] for r in rows])
    dev = np.array([float(r["dev_m"]) for r in rows])
    keep = t >= t[0] + CUT_S
    return t[keep] - t[0], truth[keep], amcl[keep], dev[keep]


def break_jumps(xy, thr=JUMP_M):
    """单步位移超过阈值处插入 NaN，断开连线。"""
    out = xy.astype(float).copy()
    d = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    idx = np.where(d > thr)[0] + 1
    for i in idx[::-1]:
        out = np.insert(out, i, np.nan, axis=0)
    return out


def draw_map(ax, scene):
    pgm, yml = MAPS[scene]
    meta = load_yaml(yml)
    arr = read_pgm(pgm)
    res = float(meta["resolution"])
    ox, oy, _ = [float(v) for v in meta["origin"].strip("[]").split(",")]
    h, w = arr.shape
    ext = (ox, ox + w * res, oy, oy + h * res)
    ax.imshow(arr, cmap="gray", origin="upper", extent=ext,
              vmin=0, vmax=255, interpolation="nearest", zorder=0)
    ax.set_xlim(ext[0], ext[1])
    ax.set_ylim(ext[2], ext[3])
    ax.set_aspect("equal")
    return ext


def main():
    figstyle.setup()
    geo = {s: json.load(open(os.path.join(PKG, "scenes", s, "geometry.json"),
                             encoding="utf-8")) for s in MAPS}

    fig = plt.figure(figsize=(7.2, 6.3))
    gs = fig.add_gridspec(2, 2, wspace=0.16, hspace=0.30,
                          left=0.075, right=0.985, top=0.955, bottom=0.115)

    for k, (stem, scene, title) in enumerate(PANELS):
        ax = fig.add_subplot(gs[k // 2, k % 2])
        ext = draw_map(ax, scene)
        _, truth, amcl, dev = load_rows(stem)
        goal = geo[scene]["goal"]
        start = geo[scene]["start"]
        ax.plot(truth[:, 0], truth[:, 1], color=figstyle.C_TRUTH, lw=1.6,
                label="真值轨迹", zorder=4)
        ax.plot(break_jumps(amcl)[:, 0], break_jumps(amcl)[:, 1],
                color=figstyle.C_FUSED, lw=1.1, ls=(0, (4, 2)),
                label="AMCL 估计轨迹", zorder=3)
        ax.plot(start["x"], start["y"], "o", ms=6, mfc="none", mew=1.3,
                color=figstyle.C_ACCENT, label="起点", zorder=6)
        ax.plot(goal["x"], goal["y"], "*", ms=11, color=figstyle.C_WARN,
                mec="#8a3b22", mew=0.5, label="目标点", zorder=6)
        ax.plot(truth[-1, 0], truth[-1, 1], "X", ms=7.5,
                color=figstyle.C_TRUTH, zorder=6)
        ax.plot(amcl[-1, 0], amcl[-1, 1], "X", ms=7.5,
                color=figstyle.C_FUSED, mec="#7a1f2b", mew=0.5, zorder=6)

        end_dev = float(np.hypot(*(amcl[-1] - truth[-1])))
        if end_dev < 3.0:
            ax.annotate("", xy=tuple(amcl[-1]), xytext=tuple(truth[-1]),
                        arrowprops=dict(arrowstyle="<->", color="#333333",
                                        lw=0.8, shrinkA=3, shrinkB=3),
                        zorder=7)
            ax.text(*LABEL_POS.get(stem, (truth[-1, 0] - 0.3,
                                         truth[-1, 1] - 0.85)),
                    "终点偏差 %.2f m" % end_dev, fontsize=7.2,
                    ha="left", va="center", zorder=8,
                    bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.5))
        else:
            ax.annotate("AMCL 终点偏离\n真值 %.2f m" % end_dev,
                        xy=tuple(amcl[-1]), xytext=(-4.9, -3.6),
                        fontsize=7.2, zorder=8,
                        arrowprops=dict(arrowstyle="->", color="#333333",
                                        lw=0.7, shrinkA=1, shrinkB=3),
                        bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.5))
            ax.text(ext[0] + 0.2, ext[2] + 0.15, "AMCL 越出地图部分已裁剪",
                    fontsize=6.6, va="bottom", color="#444444", zorder=8,
                    bbox=dict(fc="white", ec="none", alpha=0.75, pad=1.2))

        ax.set_title(title, pad=5, fontsize=9)
        ax.set_xlabel("x [m]", labelpad=1)
        ax.set_ylabel("y [m]", labelpad=1)
        ax.tick_params(labelsize=7, pad=1.5)
        ax.grid(alpha=0.18, ls=":", lw=0.5)

    # （d）五轮偏差时程
    ax = fig.add_subplot(gs[1, 1])
    for stem, label, color, lw in CURVES:
        t, _, _, dev = load_rows(stem)
        ax.semilogy(t - CUT_S, dev, lw=lw, color=color, label=label)
    ax.axhline(1.0, color="#888888", ls=":", lw=0.8)
    ax.text(150, 1.12, "1 m", fontsize=6.6, color="#555555")
    ax.set_xlabel("轮次内相对时间 [s]", labelpad=1)
    ax.set_ylabel("真值—AMCL 位置偏差 [m]", labelpad=1)
    ax.set_title("（d）五轮位置偏差时程（对数纵轴）", pad=5, fontsize=9)
    ax.set_ylim(0.008, 120)
    ax.set_xlim(0, None)
    ax.grid(alpha=0.25, ls=":", lw=0.5, which="both")
    ax.tick_params(labelsize=7, pad=1.5)
    ax.annotate("67.3 m", xy=(88, 67.3), xytext=(96, 20), fontsize=7,
                color="#a3283a",
                arrowprops=dict(arrowstyle="->", color="#a3283a", lw=0.7))
    ax.legend(loc="upper right", framealpha=0.88, fontsize=6.4,
              borderpad=0.35, labelspacing=0.25, handlelength=1.5)

    # 统一图例（图下方一行）
    handles = [
        plt.Line2D([], [], color=figstyle.C_TRUTH, lw=1.6, label="真值轨迹"),
        plt.Line2D([], [], color=figstyle.C_FUSED, lw=1.1, ls=(0, (4, 2)),
                   label="AMCL 估计轨迹"),
        plt.Line2D([], [], color=figstyle.C_ACCENT, marker="o", ls="none",
                   mfc="none", ms=6, mew=1.3, label="起点"),
        plt.Line2D([], [], color=figstyle.C_WARN, marker="*", ls="none",
                   ms=10, label="目标点"),
        plt.Line2D([], [], color="#555555", marker="X", ls="none", ms=7,
                   label="轨迹终点"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False,
               bbox_to_anchor=(0.5, 0.005), fontsize=7.2,
               handletextpad=0.5, columnspacing=1.4)

    figstyle.save(fig, OUT, "fig6-3_false_success_traj")


if __name__ == "__main__":
    main()
