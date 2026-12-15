"""结果绘图：路径对比、平滑指标、曲率剖面、跟踪轨迹与误差曲线。"""

from __future__ import annotations

from typing import Dict, Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Patch

from .geometry import menger_curvature

STAGE_STYLE = {
    "raw": ("#9e9e9e", "--", 1.1, "raw grid path"),
    "nodes": ("#f39c12", ":", 1.6, "line-of-sight"),
    "bezier": ("#2166ac", "-", 2.6, "cubic Bezier"),
    "bspline": ("#c0392b", "--", 2.0, "cubic B-spline"),
}
PLANNERS = ["Dijkstra", "A*", "RRT*"]


def _occupancy_rgb(grid) -> np.ndarray:
    raw = grid.raw
    rgb = np.ones(raw.shape + (3,), dtype=float)
    rgb[raw < 100] = (0.0, 0.0, 0.0)
    unknown = (raw >= 100) & (raw < 230)
    rgb[unknown] = (0.80, 0.80, 0.80)
    return rgb


def _draw_map(ax, grid, bounds):
    ext = (grid.origin[0], grid.origin[0] + grid.width * grid.resolution,
           grid.origin[1], grid.origin[1] + grid.height * grid.resolution)
    ax.imshow(_occupancy_rgb(grid), origin="lower", extent=ext,
              interpolation="nearest")
    ax.set_xlim(bounds[0], bounds[1])
    ax.set_ylim(bounds[2], bounds[3])
    ax.set_aspect("equal")
    ax.grid(alpha=0.2)


def _crop(scenario: Dict, margin: float = 0.9):
    pts = [np.asarray(stages["raw"]) for stages in scenario["paths"].values()]
    allp = np.vstack(pts) if pts else np.zeros((1, 2))
    return (allp[:, 0].min() - margin, allp[:, 0].max() + margin,
            allp[:, 1].min() - margin, allp[:, 1].max() + margin)


def plot_scenario_paths(grid, scenario: Dict, out_path: str) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(19.5, 6.4), dpi=130)
    bounds = _crop(scenario)
    for ax, planner in zip(axes, PLANNERS):
        _draw_map(ax, grid, bounds)
        stages = scenario["paths"].get(planner)
        if stages is None:
            ax.set_title("%s (no path)" % planner)
            continue
        for stage in ("raw", "nodes", "bezier", "bspline"):
            xy = stages[stage]
            color, style, lw, label = STAGE_STYLE[stage]
            ax.plot(xy[:, 0], xy[:, 1], style, color=color, lw=lw, label=label)
        ax.plot(*scenario["start"], "o", ms=9, mfc="none", mec="#2b2b2b", mew=2)
        ax.plot(*scenario["goal"], "*", ms=15, mfc="#f1c40f", mec="#2b2b2b",
                mew=1.2)
        ax.annotate("start", scenario["start"], xytext=(6, -12),
                    textcoords="offset points", fontsize=8)
        ax.annotate("goal", scenario["goal"], xytext=(6, 6),
                    textcoords="offset points", fontsize=8)
        ax.set_title("%s / %s" % (scenario["id"], planner), fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
    axes[0].legend(loc="best", fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_smoothing_metrics(agg: Dict[str, Dict[str, float]], out_path: str) -> None:
    stages = [s for s in ("nodes", "bezier", "bspline") if s in agg]
    labels = [STAGE_STYLE[s][3] for s in stages]
    panels = [
        ("length_delta_pct", "Length change vs raw [%]", False),
        ("curvature_sum_rad", "Curvature change sum [rad]", False),
        ("max_curvature_1_m", "Max curvature [1/m]", True),
        ("c1_max_jump_deg", "C1 jump [deg/cm]", True),
        ("c2_max_jump_1_m", "C2 jump [1/(m*cm)]", True),
        ("min_clearance_inflated_m", "Min clearance to inflated obs. [m]", False),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(16, 8.5), dpi=130)
    colors = [STAGE_STYLE[s][0] for s in stages]
    for ax, (key, title, logy) in zip(axes.ravel(), panels):
        vals = [agg[s][key] for s in stages]
        bars = ax.bar(range(len(vals)), vals, color=colors, alpha=0.9)
        ax.set_xticks(range(len(vals)))
        ax.set_xticklabels(labels, rotation=12, fontsize=8)
        ax.set_title(title, fontsize=10)
        if logy:
            ax.set_yscale("log")
        ax.grid(axis="y", alpha=0.25)
        for bar, v in zip(bars, vals):
            ax.annotate("%.3f" % v, (bar.get_x() + bar.get_width() / 2, v),
                        textcoords="offset points", xytext=(0, 3),
                        ha="center", fontsize=7.5)
    fig.suptitle("Smoothing metrics (%d paths; curvature and jump panels use "
                 "median)" % agg[stages[0]]["n"], fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out_path)
    plt.close(fig)


def plot_curvature_profiles(scenario: Dict, out_path: str,
                            sample_step: float = 0.05) -> None:
    """曲率沿弧长剖面；统一按 0.05 m 重采样，避免 1 cm 采样把折点曲率放大成脉冲。"""
    from .geometry import resample_arclength
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), dpi=130, sharex=True)
    for ax, planner in zip(axes, PLANNERS):
        stages = scenario["paths"].get(planner)
        if stages is None:
            continue
        for stage in ("raw", "nodes", "bezier", "bspline"):
            xy = resample_arclength(stages[stage], sample_step)
            s = np.concatenate(([0.0], np.cumsum(
                np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1])))))
            k = menger_curvature(xy)
            ax.plot(s, k, STAGE_STYLE[stage][1], color=STAGE_STYLE[stage][0],
                    lw=STAGE_STYLE[stage][2], label=STAGE_STYLE[stage][3])
        ax.set_ylabel("curvature [1/m]")
        ax.set_title(planner, fontsize=10)
        ax.grid(alpha=0.25)
        ax.set_ylim(-8.0, 8.0)
    axes[-1].set_xlabel("arc length s [m]")
    axes[0].legend(loc="upper right", fontsize=8, ncol=4)
    fig.suptitle("%s: curvature along path (resampled to %.2f m)"
                 % (scenario["id"], sample_step), fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out_path)
    plt.close(fig)


def plot_tracking_example(grid, scenario: Dict, planner: str, ref_stage: str,
                          tracking: Dict, out_path: str) -> None:
    """左：跟踪轨迹（按横向误差着色）；右上：横向/航向误差；右下：速度曲线。"""
    fig = plt.figure(figsize=(15, 6.4), dpi=130)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.05, 1.0], height_ratios=[1, 1])
    ax0 = fig.add_subplot(gs[:, 0])
    ax1 = fig.add_subplot(gs[0, 1])
    ax2 = fig.add_subplot(gs[1, 1], sharex=ax1)

    bounds = _crop(scenario)
    _draw_map(ax0, grid, bounds)
    ref = scenario["paths"][planner][ref_stage]
    ax0.plot(ref[:, 0], ref[:, 1], "-", color="#888888", lw=1.0, ls="--",
             label="reference (%s)" % ref_stage, zorder=2)
    xy = np.column_stack((tracking["x"], tracking["y"]))
    pts = xy.reshape(-1, 1, 2)
    segs = np.concatenate((pts[:-1], pts[1:]), axis=1)
    lc = LineCollection(segs, cmap="coolwarm", linewidths=3.2, zorder=3)
    lc.set_array(tracking["e_y"])
    lc.set_clim(-0.12, 0.12)
    ax0.add_collection(lc)
    fig.colorbar(lc, ax=ax0, shrink=0.75, label="lateral error e_y [m]")
    ax0.plot(xy[0, 0], xy[0, 1], "o", ms=8, mfc="none", mec="#2b2b2b", mew=2)
    ax0.plot(scenario["goal"][0], scenario["goal"][1], "*", ms=15,
             mfc="#f1c40f", mec="#2b2b2b", mew=1.2)
    ax0.set_title("%s / %s: pure-pursuit on %s (offset %.2f m)"
                  % (scenario["id"], planner, ref_stage, tracking["offset"]),
                  fontsize=10)
    ax0.legend(loc="best", fontsize=8)

    t = tracking["t"]
    ax1.plot(t, tracking["e_y"] * 100.0, "-", color="#2166ac", lw=1.4,
             label="lateral error")
    ax1.axhline(10.0, color="#c0392b", ls="--", lw=1.0)
    ax1.axhline(-10.0, color="#c0392b", ls="--", lw=1.0)
    ax1.set_ylabel("e_y [cm]")
    ax1.grid(alpha=0.25)
    ax1.legend(fontsize=8, loc="upper right")

    ax2.plot(t, tracking["v"], "-", color="#1b7837", lw=1.4)
    ax2.set_ylabel("v [m/s]")
    ax2.set_xlabel("t [s]")
    ax2.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_tracking_metrics(agg: Dict[str, Dict[str, float]], out_path: str) -> None:
    refs = [r for r in ("raw", "nodes", "bezier", "bspline") if r in agg]
    labels = [STAGE_STYLE[r][3] for r in refs]
    colors = [STAGE_STYLE[r][0] for r in refs]
    panels = [
        ("e_y_rms_m", "Lateral error RMS [m]", False, None),
        ("e_y_max_p90_m", "Lateral error P90 max [m]", False, 0.10),
        ("straight_e_y_max_m", "Straight-segment P90 max |e_y| [m]", False, 0.10),
        ("e_theta_rms_deg", "Heading error RMS [deg]", False, None),
        ("v_mean_m_s", "Mean speed [m/s]", False, None),
        ("time_s", "Travel time [s]", False, None),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(16, 8.5), dpi=130)
    for ax, (key, title, logy, hline) in zip(axes.ravel(), panels):
        vals = [agg[r][key] for r in refs]
        bars = ax.bar(range(len(vals)), vals, color=colors, alpha=0.9)
        ax.set_xticks(range(len(vals)))
        ax.set_xticklabels(labels, rotation=12, fontsize=8)
        ax.set_title(title, fontsize=10)
        if logy:
            ax.set_yscale("log")
        if hline is not None:
            ax.axhline(hline, color="#c0392b", ls="--", lw=1.0)
        ax.grid(axis="y", alpha=0.25)
        for bar, v in zip(bars, vals):
            ax.annotate("%.3f" % v, (bar.get_x() + bar.get_width() / 2, v),
                        textcoords="offset points", xytext=(0, 3),
                        ha="center", fontsize=7.5)
    fig.suptitle("Pure-pursuit tracking metrics (n=%d runs per reference; "
                 "all scenarios / planners / initial offsets)"
                 % agg[refs[0]]["n"], fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out_path)
    plt.close(fig)


def plot_legend_handles():
    return [Patch(facecolor=STAGE_STYLE[s][0], label=STAGE_STYLE[s][3])
            for s in ("raw", "nodes", "bezier", "bspline")]
