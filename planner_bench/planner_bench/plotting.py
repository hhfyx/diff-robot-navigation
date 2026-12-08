"""基准结果绘图：各场景路径叠加图、四项指标对比图、均值汇总图。"""

from __future__ import annotations

from typing import Dict, List, Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .grid_map import GridMap

PLANNERS = ["Dijkstra", "A*", "RRT*"]
COLORS = {"Dijkstra": "#2166ac", "A*": "#1b7837", "RRT*": "#c0392b"}
METRICS = [
    ("path_length_m", "Path length [m]", False),
    ("expansions", "Node expansions", True),
    ("time_ms", "Computation time [ms]", True),
    ("curvature_sum_rad", "Curvature change sum [rad]", False),
]


def _occupancy_rgb(grid: GridMap) -> np.ndarray:
    raw = grid.raw
    rgb = np.ones(raw.shape + (3,), dtype=float)
    rgb[raw < 100] = (0.0, 0.0, 0.0)
    unknown = (raw >= 100) & (raw < 230)
    rgb[unknown] = (0.80, 0.80, 0.80)
    return rgb


def plot_scenario_paths(grid: GridMap, scenarios: Sequence[dict],
                        out_path: str) -> None:
    """同一张地图上的多个起终点场景，各算法路径叠加。"""
    n = len(scenarios)
    fig, axes = plt.subplots(1, n, figsize=(8.0 * n, 7.0), dpi=130, squeeze=False)
    ext = [grid.origin[0], grid.origin[0] + grid.width * grid.resolution,
           grid.origin[1], grid.origin[1] + grid.height * grid.resolution]
    for ax, sc in zip(axes[0], scenarios):
        ax.imshow(_occupancy_rgb(grid), origin="lower", extent=ext,
                  interpolation="nearest")
        # 膨胀后的禁行区用红色薄层提示安全余量
        inflate_only = grid.data & ~grid.occupied
        overlay = np.zeros(inflate_only.shape + (4,), dtype=float)
        overlay[inflate_only] = (0.85, 0.1, 0.1, 0.18)
        ax.imshow(overlay, origin="lower", extent=ext, interpolation="nearest")

        for planner in PLANNERS:
            res = sc["planners"].get(planner)
            if not res or not res["success"]:
                continue
            pts = np.asarray(res["path"])
            ax.plot(pts[:, 0], pts[:, 1], color=COLORS[planner], lw=2.0,
                    label=planner, alpha=0.9)
        ax.plot(*sc["start"], marker="o", ms=9, mfc="none", mec="#2b2b2b",
                mew=2, ls="none")
        ax.plot(*sc["goal"], marker="*", ms=15, mfc="#f1c40f", mec="#2b2b2b",
                mew=1.2, ls="none")
        ax.annotate("start", sc["start"], xytext=(6, -12),
                    textcoords="offset points", fontsize=9)
        ax.annotate("goal", sc["goal"], xytext=(6, 6),
                    textcoords="offset points", fontsize=9)
        ax.set_title("%s  (%s)" % (sc["id"], sc["map"]), fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_aspect("equal")
        ax.grid(alpha=0.25)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    if labels:
        fig.legend(handles, labels, loc="upper center", ncol=3, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out_path)
    plt.close(fig)


def plot_metric_bars(rows: Sequence[dict], out_path: str) -> None:
    """按场景分组的四项指标柱状对比。"""
    scenario_ids: List[str] = []
    for r in rows:
        if r["scenario"] not in scenario_ids:
            scenario_ids.append(r["scenario"])
    lookup = {(r["scenario"], r["planner"]): r["metrics"] for r in rows}

    fig, axes = plt.subplots(2, 2, figsize=(18, 11), dpi=130)
    x = np.arange(len(scenario_ids))
    width = 0.26
    for ax, (key, label, logy) in zip(axes.ravel(), METRICS):
        for k, planner in enumerate(PLANNERS):
            vals = []
            for sid in scenario_ids:
                m = lookup.get((sid, planner))
                vals.append(m[key] if (m and m["success"]) else 0.0)
            ax.bar(x + (k - 1) * width, vals, width, label=planner,
                   color=COLORS[planner])
        ax.set_xticks(x)
        ax.set_xticklabels(scenario_ids, rotation=35, ha="right", fontsize=8)
        ax.set_ylabel(label)
        if logy:
            ax.set_yscale("log")
        ax.grid(axis="y", alpha=0.25)
        ax.set_title(label, fontsize=11)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_aggregate(aggregate: Dict[str, dict], out_path: str) -> None:
    """三种算法的均值 ± 标准差汇总。"""
    fig, axes = plt.subplots(1, 4, figsize=(18, 4.8), dpi=130)
    x = np.arange(len(PLANNERS))
    for ax, (key, label, logy) in zip(axes, METRICS):
        means = [aggregate[p]["mean_" + key] for p in PLANNERS]
        stds = [aggregate[p]["std_" + key] for p in PLANNERS]
        ax.bar(x, means, yerr=stds, capsize=5,
               color=[COLORS[p] for p in PLANNERS], alpha=0.9)
        ax.set_xticks(x)
        ax.set_xticklabels(["Dijkstra", "A*", "RRT*"], rotation=12, fontsize=9)
        ax.set_title(label, fontsize=10)
        if logy:
            ax.set_yscale("log")
        else:
            ax.set_ylim(bottom=0.0)
        ax.grid(axis="y", alpha=0.25)
        for xi, m in zip(x, means):
            text = ("{:,}".format(int(round(m))) if key == "expansions" else
                    "%.1f" % m if key == "time_ms" else "%.2f" % m)
            ax.annotate(text, (xi, m), textcoords="offset points",
                        xytext=(0, 5), ha="center", fontsize=7.5)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
