#!/usr/bin/env python3
"""图3-4：四个场景的栅格地图（2×2 对比，同比例 + 1 m 比例尺）。

数据：仓库内 map_server 栅格（PGM + YAML），只读使用，不修改。
输出：2026-12-15/figs/fig3_4_scene_maps.{png,pdf}
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
import figstyle

PKG = "/home/hhf/bishe/diff-robot-navigation/src/diffbot_nav"
OUT = "/home/hhf/bishe/2026-12-15/figs"

SCENES = [
    ("acceptance_15x12", os.path.join(PKG, "maps"), "验收场景（15 m × 12 m）"),
    ("restaurant", os.path.join(PKG, "scenes", "restaurant", "map"), "餐厅场景（14 m × 10 m）"),
    ("hotel", os.path.join(PKG, "scenes", "hotel", "map"), "酒店场景（16 m × 9 m）"),
    ("classroom", os.path.join(PKG, "scenes", "classroom", "map"), "教室场景（14 m × 9 m）"),
]
LETTERS = ["a", "b", "c", "d"]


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


def main():
    figstyle.setup()
    maps = []
    for stem, d, title in SCENES:
        y = load_yaml(os.path.join(d, stem + ".yaml"))
        arr = read_pgm(os.path.join(d, y["image"]))
        res = float(y["resolution"])
        ox, oy, _ = [float(v) for v in y["origin"].strip("[]").split(",")]
        maps.append((arr, res, ox, oy, title))

    fig = plt.figure(figsize=(7.0, 4.9))
    gs = fig.add_gridspec(2, 2, wspace=0.06, hspace=0.16,
                          left=0.02, right=0.98, top=0.955, bottom=0.075)

    for k, (arr, res, ox, oy, title) in enumerate(maps):
        ax = fig.add_subplot(gs[k // 2, k % 2])
        h, w = arr.shape
        ext = (ox, ox + w * res, oy, oy + h * res)
        ax.imshow(arr, cmap="gray", origin="upper", extent=ext,
                  vmin=0, vmax=255, interpolation="nearest")
        ax.set_xlim(ext[0], ext[1])
        ax.set_ylim(ext[2], ext[3])
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_linewidth(0.7)
            s.set_color("#333333")
        ax.set_title("（%s）%s" % (LETTERS[k], title), pad=4)

        # 1 m 比例尺（左下角）
        x0, y0 = ext[0], ext[2]
        sx, sy = x0 + 0.05 * (ext[1] - ext[0]), y0 + 0.06 * (ext[3] - ext[2])
        ax.plot([sx, sx + 1.0], [sy, sy], color="black", lw=2.2,
                solid_capstyle="butt", zorder=5)
        ax.text(sx + 0.5, sy + 0.12, "1 m", ha="center", va="bottom",
                fontsize=6.5, zorder=5,
                bbox=dict(fc="white", ec="none", alpha=0.75, pad=0.6))

        if k == 0:
            handles = [Patch(fc="#000000", ec="#666666", lw=0.4, label="占用"),
                       Patch(fc="#ffffff", ec="#666666", lw=0.4, label="空闲"),
                       Patch(fc="#cdcdcd", ec="#666666", lw=0.4, label="未知")]

    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False,
               bbox_to_anchor=(0.5, 0.005), fontsize=8,
               handlelength=1.2, handleheight=1.0, columnspacing=2.0)

    figstyle.save(fig, OUT, "fig3-4_scene_maps")


if __name__ == "__main__":
    main()
