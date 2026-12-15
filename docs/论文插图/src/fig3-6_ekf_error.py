#!/usr/bin/env python3
"""图3-6：EKF 融合前后位姿误差对比。

数据：2026-12-14/ekf_amcl/data/ekf/T{1..4}_r{1..3}.csv（只读，n=3）
      T3 首跑撞墙的无效样本已归档在 _invalid_T3_wall/，不参与统计。
指标口径直接复用 2026-12-14/ekf_amcl/scripts/analyze_ekf.py（起点相对坐标）。
输出：2026-12-15/figs/fig3_6_ekf_error.{png,pdf}
"""
import glob
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib.pyplot as plt
import matplotlib.ticker as mticker
import figstyle

EKF_ROOT = "/home/hhf/bishe/2026-12-14/ekf_amcl"
sys.path.insert(0, os.path.join(EKF_ROOT, "scripts"))
import analyze_ekf as ae  # noqa: E402

OUT = "/home/hhf/bishe/2026-12-15/figs"
TRAJS = ["T1", "T2", "T3", "T4"]
TICK = {"T1": "T1\n直线", "T2": "T2\n原地旋转", "T3": "T3\n复合矩形", "T4": "T4\n复合8字"}
TCOLOR = {"T3": "#1f4e79", "T4": "#2a9d8f"}


def collect():
    runs = defaultdict(list)
    for path in sorted(glob.glob(os.path.join(EKF_ROOT, "data", "ekf", "T*_r*.csv"))):
        traj = os.path.basename(path).split("_r")[0]
        res = ae.one_run(path)
        if res is None:
            print("[fig3-6] 跳过样本不足文件:", path)
            continue
        runs[traj].append(res)
    return runs


def bars(ax, recs, metric, scale, ylabel, ylim):
    w = 0.36
    for k, sensor in enumerate(("raw", "fused")):
        vals = []
        for traj in TRAJS:
            v = [r for r in recs if r["traj"] == traj and r["sensor"] == sensor
                 and r["metric"] == metric]
            vals.append(v[0]["mean"] * scale if v else np.nan)
        xs = np.arange(len(TRAJS)) + (k - 0.5) * w
        ax.bar(xs, vals, w, color=figstyle.C_RAW if sensor == "raw" else figstyle.C_FUSED,
               label="轮式里程计（融合前）" if sensor == "raw" else "EKF 融合后",
               edgecolor="white", linewidth=0.6, zorder=3)
        for x, v in zip(xs, vals):
            if np.isfinite(v):
                ax.text(x, v * 1.22, ("%.1f" % v) if v >= 10 else ("%.2f" % v),
                        ha="center", va="bottom", fontsize=6.3, rotation=90,
                        color="#333333", zorder=4)
    ax.set_yscale("log")
    ax.set_ylim(*ylim)
    ax.set_xticks(np.arange(len(TRAJS)))
    ax.set_xticklabels([TICK[t] for t in TRAJS], fontsize=7.2)
    ax.set_ylabel(ylabel)
    ax.yaxis.set_major_formatter(mticker.LogFormatterSciNotation(labelOnlyBase=False))
    ax.grid(True, axis="y", which="both", ls=":", lw=0.5, alpha=0.6)
    ax.set_axisbelow(True)


def main():
    figstyle.setup()
    runs = collect()
    recs = ae.summarize(runs)
    print("[fig3-6] 样本数:", {k: len(v) for k, v in sorted(runs.items())})

    fig = plt.figure(figsize=(7.2, 5.5))
    gs = fig.add_gridspec(2, 2, wspace=0.24, hspace=0.34,
                          left=0.085, right=0.985, top=0.94, bottom=0.10)

    # (a) 位置 RMSE
    ax = fig.add_subplot(gs[0, 0])
    bars(ax, recs, "rmse_pos", 1000.0, "位置 RMSE [mm]", (0.8, 2000))
    ax.set_title("（a）位置 RMSE（n=3）", pad=5)
    ax.legend(loc="upper left", framealpha=0.9, fontsize=6.6, borderpad=0.3)

    # (b) 航向 RMSE
    ax = fig.add_subplot(gs[0, 1])
    bars(ax, recs, "rmse_yaw", 1000.0, "航向 RMSE [mrad]", (0.2, 3000))
    ax.set_title("（b）航向 RMSE（n=3）", pad=5)
    ax.legend(loc="upper left", framealpha=0.9, fontsize=6.6, borderpad=0.3)

    # (c) 位置误差时程
    ax = fig.add_subplot(gs[1, 0])
    for traj in ("T3", "T4"):
        for i, r in enumerate(runs[traj]):
            m = r["fused"]["_m"]
            t = m["t"] - m["t"][0]
            ax.plot(t, r["raw"]["_m"]["e_p"], ls="--", lw=0.9, alpha=0.6,
                    color=TCOLOR[traj],
                    label="%s 融合前" % traj if i == 0 else None)
            ax.plot(t, m["e_p"], ls="-", lw=1.3, alpha=0.95,
                    color=TCOLOR[traj],
                    label="%s 融合后" % traj if i == 0 else None)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("位置误差 [m]")
    ax.set_title("（c）复合轨迹位置误差时程", pad=5)
    ax.set_ylim(0, 0.82)
    ax.set_xlim(0, None)
    fused_max = max(r["fused"]["max_pos_err"]
                    for traj in ("T3", "T4") for r in runs[traj])
    ax.text(0.98, 0.06, "融合后最大 %.3f m" % fused_max, transform=ax.transAxes,
            ha="right", va="bottom", fontsize=7,
            bbox=dict(fc="white", ec="#cccccc", lw=0.5, pad=2.0))
    ax.grid(True, ls=":", lw=0.5, alpha=0.6)
    ax.legend(loc="upper left", fontsize=6.4, framealpha=0.9, borderpad=0.3,
              labelspacing=0.25)
    ax.set_axisbelow(True)

    # (d) T4 平面轨迹
    ax = fig.add_subplot(gs[1, 1])
    r = runs["T4"][0]
    m = r["fused"]["_m"]
    ax.plot(m["gt_x"], m["gt_y"], color=figstyle.C_TRUTH, lw=1.8, label="真值")
    ax.plot(r["raw"]["_m"]["f_x"], r["raw"]["_m"]["f_y"], color=figstyle.C_RAW,
            lw=1.2, ls="--", label="轮式里程计")
    ax.plot(m["f_x"], m["f_y"], color=figstyle.C_FUSED, lw=1.3,
            label="EKF 融合后")
    ax.plot(m["gt_x"][0], m["gt_y"][0], "o", ms=5.5, mfc="none", mew=1.2,
            color=figstyle.C_ACCENT)
    ax.set_aspect("equal")
    ax.set_ylim(-0.72, 1.16)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("（d）T4 复合8字轨迹（起点相对坐标）", pad=5)
    ax.grid(True, ls=":", lw=0.5, alpha=0.6)
    ax.legend(loc="upper left", fontsize=6.4, framealpha=0.9, borderpad=0.3,
              labelspacing=0.22)
    ax.set_axisbelow(True)

    figstyle.save(fig, OUT, "fig3-6_ekf_error")


if __name__ == "__main__":
    main()
