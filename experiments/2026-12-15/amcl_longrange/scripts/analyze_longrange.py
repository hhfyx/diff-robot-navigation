#!/usr/bin/env python3
"""长距离动态场景 AMCL 对照分析。

输入：
    results/raw/<scene>_<config>_runs.json   每轮导航结果（nav/truth/false success、误差、耗时）
    data/<scene>_<config>/run<k>.csv          每轮 10 Hz 真值/AMCL 位姿序列
输出：
    results/amcl_longrange_trials.csv         逐轮指标（含漂移判定）
    results/amcl_longrange_summary.csv        场景 × 配置聚合
    results/amcl_longrange_report.md          对照表 + 明细 + 图
    results/figs/*.png

漂移判据沿用 docs/分析_AMCL漂移根因_2026-12-14.md：
    位置偏差 > 0.5 m 且连续保持 ≥0.5 s 记为一次漂移（起点为 onset）；
    B 型突发跳变：相邻样本 AMCL 位置跳变 > 1.0 m；
    A 型平缓累积：末段（最后 5 s 均值）仍 > 0.5 m；
    C 型漂移后恢复：峰值 > 0.5 m 但末段已回落到 0.5 m 以内。
每轮统一裁掉前 2 s（initialpose 后的收敛段）。
"""
import csv
import glob
import json
import math
import os
import statistics as st
import warnings

import numpy as np

warnings.filterwarnings("ignore")

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DATA = os.path.join(ROOT, "data")
RAW = os.path.join(ROOT, "results", "raw")
RES = os.path.join(ROOT, "results")
FIGS = os.path.join(RES, "figs")

SCENES = [("classroom", "教室"), ("restaurant", "餐厅")]
CONFIGS = [("default", "默认参数"), ("beam_tuned", "beam + tuned α")]
CROP_S = 2.0            # 裁掉 initialpose 后的收敛段
DRIFT_TH = 0.5          # 漂移阈值 m
JUMP_TH = 1.0           # B 型跳变阈值 m
HOLD_S = 0.5            # 连续超阈时长
END_WIN_S = 5.0         # 末段窗口


def read_csv(path):
    t, gt, am = [], [], []
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            try:
                tt = float(r["t"])
                gx, gy, gyaw = float(r["x"]), float(r["y"]), float(r["yaw"])
            except (KeyError, ValueError, TypeError):
                continue
            t.append(tt)
            gt.append((gx, gy, gyaw))
            try:
                am.append((float(r["amcl_x"]), float(r["amcl_y"]),
                           float(r["amcl_yaw"])))
            except (KeyError, ValueError, TypeError):
                am.append(None)
    return np.array(t), gt, am


def classify(csv_path):
    """返回单轮漂移指标；无有效 AMCL 数据返回 None。"""
    t, gt, am = read_csv(csv_path)
    if len(t) < 20:
        return None
    keep = [i for i in range(len(t)) if am[i] is not None]
    if len(keep) < 20:
        return None
    tk = t[keep] - t[keep[0]]
    sel = tk >= CROP_S
    if sel.sum() < 10:
        sel = np.ones(len(tk), dtype=bool)
    tk = tk[sel]
    xy = np.array([(am[i][0], am[i][1]) for i in keep])[sel]
    gxy = np.array([(gt[i][0], gt[i][1]) for i in keep])[sel]
    dev = np.hypot(xy[:, 0] - gxy[:, 0], xy[:, 1] - gxy[:, 1])
    dt = float(np.median(np.diff(tk))) if len(tk) > 1 else 0.1

    # onset：dev>0.5 连续保持 ≥0.5 s 的首个时刻
    onset = None
    i = 0
    while i < len(dev):
        if dev[i] <= DRIFT_TH:
            i += 1
            continue
        j = i
        while j < len(dev) and dev[j] > DRIFT_TH:
            j += 1
        if tk[j - 1] - tk[i] >= HOLD_S:
            onset = float(tk[i])
            break
        i = j
    jump = float(np.max(np.hypot(*np.diff(xy, axis=0).T))) if len(xy) > 2 else 0.0
    end = float(np.mean(dev[tk >= tk[-1] - END_WIN_S]))
    peak = float(np.max(dev))
    if onset is not None:
        if jump > JUMP_TH:
            typ = "B"
        elif end > DRIFT_TH:
            typ = "A"
        elif peak > DRIFT_TH:
            typ = "C"
        else:
            typ = "无"
    else:
        typ = "无"
    dur = float(tk[-1])
    return {
        "n_samples": int(len(tk)),
        "amcl_coverage": round(len(keep) / max(1, len(t)), 3),
        "max_dev_m": round(peak, 3),
        "final_dev_m": round(float(dev[-1]), 3),
        "end_dev_m": round(end, 3),
        "max_jump_m": round(jump, 3),
        "over_0_5_s": round(float(np.sum(dev > DRIFT_TH) * dt), 1),
        "over_1_0_s": round(float(np.sum(dev > 1.0) * dt), 1),
        "drift": int(typ != "无"),
        "drift_type": typ,
        "drift_onset_s": round(onset, 1) if onset is not None else "",
        "drift_phase": ("中途" if onset is not None and onset / max(dur, 1e-6) < 0.7
                        else ("终点前" if onset is not None else "")),
        "dur_s": round(dur, 1),
    }


def stats(vals):
    vals = [v for v in vals if isinstance(v, (int, float)) and
            not isinstance(v, bool) and not (isinstance(v, float) and math.isnan(v))]
    if not vals:
        return None
    return {
        "n": len(vals), "mean": float(np.mean(vals)),
        "median": float(np.median(vals)), "std": float(np.std(vals)),
        "min": float(np.min(vals)), "max": float(np.max(vals)),
    }


def fisher(table):
    """2×2 列联表的 Fisher 精确检验（表格形式 [[a,b],[c,d]]）。"""
    try:
        from scipy.stats import fisher_exact
        _, p = fisher_exact(table)
        return float(p)
    except Exception:
        return None


def load_group(scene, config):
    out = os.path.join(RAW, "%s_%s_runs.json" % (scene, config))
    if not os.path.exists(out):
        return []
    with open(out, encoding="utf-8") as f:
        d = json.load(f)
    rows = []
    for r in d.get("runs", []):
        k = r.get("run")
        csv_path = os.path.join(DATA, "%s_%s" % (scene, config),
                                "run%d.csv" % k)
        info = classify(csv_path) if os.path.exists(csv_path) else None
        row = {
            "scene": scene, "config": config, "run": k,
            "nav_success": int(bool(r.get("nav_success"))),
            "truth_success": int(bool(r.get("truth_success"))),
            "false_success": int(bool(r.get("false_success"))),
            "status_code": r.get("status_code", ""),
            "reason": r.get("reason", ""),
            "goal_error_m": r.get("goal_error_m", ""),
            "goal_yaw_err_deg": r.get("goal_yaw_err_deg", ""),
            "elapsed_sim_s": r.get("elapsed_sim_s", ""),
            "truth_path_m": r.get("truth_path_m", ""),
            "amcl_err_final_m": r.get("amcl_err_final_m", ""),
            "amcl_err_max_m": r.get("amcl_err_max_m", ""),
            "latch_triggers": r.get("latch_triggers", 0),
            "backup_triggers": r.get("backup_triggers", 0),
        }
        if info:
            row.update(info)
        else:
            row.update({"max_dev_m": "", "final_dev_m": "", "end_dev_m": "",
                        "max_jump_m": "", "over_0_5_s": "", "over_1_0_s": "",
                        "drift": "", "drift_type": "", "drift_onset_s": "",
                        "drift_phase": "", "amcl_coverage": ""})
        rows.append(row)
    return rows


def summarize(rows):
    n = len(rows)
    if n == 0:
        return None
    ge = [r["goal_error_m"] for r in rows if r["goal_error_m"] != ""]
    ye = [r["goal_yaw_err_deg"] for r in rows if r["goal_yaw_err_deg"] != ""]
    el = [r["elapsed_sim_s"] for r in rows if r["elapsed_sim_s"] != ""]
    drift = [r for r in rows if r.get("drift") == 1]
    types = {k: sum(1 for r in rows if r.get("drift_type") == k)
             for k in ("A", "B", "C")}
    return {
        "n": n,
        "truth_success": sum(r["truth_success"] for r in rows),
        "nav_success": sum(r["nav_success"] for r in rows),
        "false_success": sum(r["false_success"] for r in rows),
        "drift_runs": len(drift),
        "drift_rate": len(drift) / n,
        "A": types["A"], "B": types["B"], "C": types["C"],
        "goal_err": stats(ge), "yaw_err": stats(ye), "elapsed": stats(el),
        "goal_err_ok": stats([r["goal_error_m"] for r in rows
                              if r["truth_success"] and r["goal_error_m"] != ""]),
        "max_dev": stats([r["max_dev_m"] for r in rows
                          if r["max_dev_m"] != ""]),
        "over_0_5": sum(r["over_0_5_s"] for r in rows
                        if r["over_0_5_s"] != ""),
    }


def fmt(s, key, nd=3):
    if not s or s.get(key) is None:
        return "-"
    return ("%." + str(nd) + "f") % s[key]


def main():
    os.makedirs(FIGS, exist_ok=True)
    all_rows, groups = [], {}
    for scene, _ in SCENES:
        for config, _ in CONFIGS:
            rows = load_group(scene, config)
            if not rows:
                print("[analyze] 缺 %s/%s" % (scene, config))
                continue
            groups[(scene, config)] = rows
            all_rows.extend(rows)

    if not all_rows:
        print("[analyze] 没有可用数据")
        return

    # 逐轮 CSV
    fields = ["scene", "config", "run", "nav_success", "truth_success",
              "false_success", "status_code", "reason", "goal_error_m",
              "goal_yaw_err_deg", "elapsed_sim_s", "truth_path_m",
              "amcl_err_final_m", "amcl_err_max_m", "max_dev_m",
              "final_dev_m", "end_dev_m", "max_jump_m", "over_0_5_s",
              "over_1_0_s", "drift", "drift_type", "drift_onset_s",
              "drift_phase", "amcl_coverage", "n_samples", "latch_triggers",
              "backup_triggers"]
    with open(os.path.join(RES, "amcl_longrange_trials.csv"), "w",
              newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(all_rows)

    summary = {k: summarize(v) for k, v in groups.items()}
    sfields = ["scene", "config", "n", "truth_success", "nav_success",
               "false_success", "false_success_rate", "drift_runs",
               "drift_rate", "A", "B", "C", "goal_err_mean", "goal_err_median",
               "goal_err_max", "yaw_err_mean", "yaw_err_max",
               "elapsed_mean", "elapsed_median", "elapsed_max",
               "max_dev_max", "over_0_5_total_s"]
    with open(os.path.join(RES, "amcl_longrange_summary.csv"), "w",
              newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(sfields)
        for (scene, config), s in summary.items():
            w.writerow([
                scene, config, s["n"], s["truth_success"], s["nav_success"],
                s["false_success"], "%.3f" % (s["false_success"] / s["n"]),
                s["drift_runs"], "%.3f" % s["drift_rate"], s["A"], s["B"],
                s["C"], fmt(s["goal_err"], "mean"), fmt(s["goal_err"], "median"),
                fmt(s["goal_err"], "max"), fmt(s["yaw_err"], "mean", 1),
                fmt(s["yaw_err"], "max", 1), fmt(s["elapsed"], "mean", 1),
                fmt(s["elapsed"], "median", 1), fmt(s["elapsed"], "max", 1),
                fmt(s["max_dev"], "max"), "%.1f" % s["over_0_5"]])

    # ---------- 报告 ----------
    L = ["# 长距离动态场景 AMCL 参数对照报告（教室 / 餐厅，各 10 轮）", ""]
    L.append("判据：漂移 = AMCL 与真值偏差 > %.1f m 且连续保持 ≥%.1f s；"
             "B 型 = 相邻样本跳变 > %.1f m；A 型 = 末段仍 > %.1f m；"
             "C 型 = 峰值超阈但末段回落。每轮裁掉 initialpose 后 %.1f s。"
             % (DRIFT_TH, HOLD_S, JUMP_TH, DRIFT_TH, CROP_S))
    L.append("")
    L.append("## 1. 两场景 × 两配置对照表")
    L.append("")
    L.append("| 场景 | 配置 | 轮数 | 真值成功 | 导航器自报成功 | 假成功 | 假成功率 "
             "| 漂移轮次 | 漂移率 | A/B/C | 终点误差均值 [m] | 终点误差中位数 [m] "
             "| 终点误差最大 [m] | 末朝向差均值 [°] | 耗时均值 [s] | 耗时中位数 [s] "
             "| 耗时最大 [s] |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    sname = dict(SCENES)
    cname = dict(CONFIGS)
    for (scene, config), s in summary.items():
        L.append("| %s | %s | %d | %d/%d | %d | %d | %d/%d (%.0f%%) | %d/%d (%.0f%%) | "
                 "%d/%d/%d | %s | %s | %s | %s | %s | %s | %s |" % (
                     sname[scene], cname[config], s["n"], s["truth_success"],
                     s["n"], s["nav_success"], s["false_success"],
                     s["false_success"], s["n"],
                     100.0 * s["false_success"] / s["n"], s["drift_runs"], s["n"],
                     100.0 * s["drift_rate"], s["A"], s["B"], s["C"],
                     fmt(s["goal_err"], "mean"), fmt(s["goal_err"], "median"),
                     fmt(s["goal_err"], "max"),
                     fmt(s["yaw_err"], "mean", 1), fmt(s["elapsed"], "mean", 1),
                     fmt(s["elapsed"], "median", 1), fmt(s["elapsed"], "max", 1)))
    L.append("")

    # Fisher 检验（同场景两配置）
    L.append("### 组间差异检验（同场景，n=10 vs n=10）")
    L.append("")
    L.append("| 场景 | 指标 | 默认参数 | beam + tuned α | Fisher p |")
    L.append("|---|---|---|---|---|")
    for scene, _ in SCENES:
        a = summary.get((scene, "default"))
        b = summary.get((scene, "beam_tuned"))
        if not a or not b:
            continue
        for label, key in (("漂移轮次", "drift_runs"),
                           ("假成功", "false_success")):
            p = fisher([[a[key], a["n"] - a[key]], [b[key], b["n"] - b[key]]])
            L.append("| %s | %s | %d/%d | %d/%d | %s |" % (
                sname[scene], label, a[key], a["n"], b[key], b["n"],
                "-" if p is None else "%.3f" % p))
    L.append("")
    L.append("> Fisher 精确检验为两档二分类的 2×2 检验；n=10 时 p<0.05 需要两组差异较大，"
             "p≥0.05 只能说明本轮样本量不足以判定差异显著。")
    L.append("")

    L.append("## 2. 漂移逐轮明细")
    L.append("")
    L.append("| 场景 | 配置 | 轮 | 漂移类型 | 起始 [s] | 峰值 [m] | 末段 [m] "
             "| 最大跳变 [m] | >0.5 m 时长 [s] | 导航器 | 真值终点误差 [m] |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for (scene, config), rows in groups.items():
        for r in rows:
            if r.get("drift") != 1:
                continue
            L.append("| %s | %s | %d | %s | %s | %s | %s | %s | %s | %s | %s |" % (
                sname[scene], cname[config], r["run"], r["drift_type"],
                r["drift_onset_s"], r["max_dev_m"], r["end_dev_m"],
                r["max_jump_m"], r["over_0_5_s"],
                "成功" if r["nav_success"] else "未成功", r["goal_error_m"]))
    L.append("")

    L.append("## 3. 失败与假成功明细")
    L.append("")
    L.append("| 场景 | 配置 | 轮 | 结果 | 状态码 | 终点误差 [m] | 末朝向差 [°] "
             "| 耗时 [s] | AMCL 峰值偏差 [m] |")
    L.append("|---|---|---|---|---|---|---|---|---|")
    any_fail = False
    for (scene, config), rows in groups.items():
        for r in rows:
            if r["truth_success"]:
                continue
            any_fail = True
            res = "假成功" if r["false_success"] else (
                "超时" if "timeout" in str(r["reason"]).lower() else "失败")
            L.append("| %s | %s | %d | %s | %s | %s | %s | %s | %s |" % (
                sname[scene], cname[config], r["run"], res, r["status_code"],
                r["goal_error_m"], r["goal_yaw_err_deg"], r["elapsed_sim_s"],
                r.get("max_dev_m", "")))
    if not any_fail:
        L.append("| - | - | - | 无失败 | - | - | - | - | - |")
    L.append("")

    # ---------- 作废轮次（中途中断/被外部打断，不计入统计） ----------
    ex_path = os.path.join(RES, "excluded_runs.json")
    if os.path.exists(ex_path):
        try:
            with open(ex_path, encoding="utf-8") as f:
                ex = json.load(f)
        except Exception:
            ex = []
        if ex:
            L.append("## 4. 作废轮次记录（不计入上述统计）")
            L.append("")
            L.append("| 场景 | 配置 | 轮次 | 尝试 | 耗时 [s] | 终点误差 [m] | 原因 | 说明 |")
            L.append("|---|---|---|---|---|---|---|---|")
            for r in ex:
                L.append("| %s | %s | %d | %s | %s | %s | %s | %s |" % (
                    sname.get(r.get("scene"), r.get("scene")),
                    cname.get(r.get("config"), r.get("config")),
                    r.get("run", 0), r.get("attempt", "-"),
                    r.get("elapsed_sim_s", "-"), r.get("goal_error_m", "-"),
                    r.get("reason", "-"), r.get("note", "-")))
            L.append("")

    # ---------- 图 ----------
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plot_bars(summary, plt)
        plot_box(groups, plt)
        plot_dev_curves(groups, plt)
        L.append("## 5. 图")
        L.append("")
        L.append("![bars](figs/longrange_rates.png)")
        L.append("")
        L.append("![box](figs/longrange_box.png)")
        L.append("")
        L.append("![curves](figs/longrange_dev_curves.png)")
        L.append("")
    except Exception as e:
        print("画图失败:", e)

    with open(os.path.join(RES, "amcl_longrange_report.md"), "w",
              encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")

    for (scene, config), s in summary.items():
        print("%-10s %-10s n=%d 真值成功 %d 假成功 %d 漂移 %d (A%d/B%d/C%d) "
              "终点均值 %.3f 耗时均值 %.1f"
              % (scene, config, s["n"], s["truth_success"], s["false_success"],
                 s["drift_runs"], s["A"], s["B"], s["C"],
                 s["goal_err"]["mean"] if s["goal_err"] else -1,
                 s["elapsed"]["mean"] if s["elapsed"] else -1))
    print("写出 results/amcl_longrange_trials.csv / _summary.csv / _report.md")


def group_keys(groups):
    return [k for k in groups]


def plot_bars(summary, plt):
    keys = [k for k in summary]
    labels = ["%s\n%s" % (dict(SCENES)[s], "默认" if c == "default" else "beam+α")
              for s, c in keys]
    x = np.arange(len(keys))
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    w = 0.38
    axes[0].bar(x - w / 2, [summary[k]["truth_success"] for k in keys], w,
                label="truth success", color="#55a868")
    axes[0].bar(x + w / 2, [summary[k]["false_success"] for k in keys], w,
                label="false success", color="#c44e52")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, fontsize=8)
    axes[0].set_ylabel("runs (of 10)")
    axes[0].set_title("navigation outcome by truth")
    axes[0].legend(fontsize=8)
    axes[0].grid(True, axis="y", ls=":")
    axes[1].bar(x, [summary[k]["drift_runs"] for k in keys], 0.5,
                color="#4c72b0")
    for i, k in enumerate(keys):
        s = summary[k]
        axes[1].text(i, s["drift_runs"] + 0.05, "A%d/B%d/C%d"
                     % (s["A"], s["B"], s["C"]), ha="center", fontsize=8)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels, fontsize=8)
    axes[1].set_ylim(0, max(1, max(summary[k]["drift_runs"] for k in keys)) + 1.5)
    axes[1].set_ylabel("runs with drift (>0.5 m)")
    axes[1].set_title("AMCL drift occurrence")
    axes[1].grid(True, axis="y", ls=":")
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS, "longrange_rates.png"), dpi=150)
    plt.close(fig)


def plot_box(groups, plt):
    keys = list(groups)
    labels = ["%s\n%s" % (dict(SCENES)[s], "默认" if c == "default" else "beam+α")
              for s, c in keys]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].boxplot([[r["goal_error_m"] for r in groups[k]
                      if r["goal_error_m"] != ""] for k in keys],
                    labels=labels)
    axes[0].axhline(0.25, color="r", ls="--", lw=1)
    axes[0].set_ylabel("truth goal error [m]")
    axes[0].set_title("end-point position error")
    axes[1].boxplot([[r["elapsed_sim_s"] for r in groups[k]
                      if r["elapsed_sim_s"] != ""] for k in keys],
                    labels=labels)
    axes[1].set_ylabel("elapsed sim time [s]")
    axes[1].set_title("mission time")
    for ax in axes:
        ax.tick_params(axis="x", labelsize=8)
        ax.grid(True, axis="y", ls=":")
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS, "longrange_box.png"), dpi=150)
    plt.close(fig)


def plot_dev_curves(groups, plt):
    """只画发生漂移的轮次，便于看清 A/B/C 形态。"""
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), sharey=False)
    for ax, (scene, _) in zip(axes, SCENES):
        drawn = 0
        for config, color in (("default", "#c44e52"), ("beam_tuned", "#4c72b0")):
            for r in groups.get((scene, config), []):
                if r.get("drift") != 1:
                    continue
                path = os.path.join(DATA, "%s_%s" % (scene, config),
                                    "run%d.csv" % r["run"])
                if not os.path.exists(path):
                    continue
                t, gt, am = read_csv(path)
                tt, dd = [], []
                for i in range(len(t)):
                    if am[i] is None:
                        continue
                    tt.append(t[i] - t[0])
                    dd.append(math.hypot(am[i][0] - gt[i][0],
                                         am[i][1] - gt[i][1]))
                if tt:
                    ax.plot(tt, dd, color=color, lw=1.2,
                            label="%s run%d (%s)" % (config, r["run"],
                                                     r["drift_type"]))
                    drawn += 1
        ax.axhline(DRIFT_TH, color="k", ls=":", lw=1)
        ax.set_title("%s: AMCL position error of drifting runs" % dict(SCENES)[scene])
        ax.set_xlabel("t since run start [s]")
        ax.set_ylabel("|AMCL - truth| [m]")
        ax.grid(True, ls=":")
        if drawn:
            ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGS, "longrange_dev_curves.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
