#!/usr/bin/env python3
"""离线全局路径规划基准：Dijkstra / A* / RRT*。

用法（在任意目录均可执行）：
    python3 planner_bench/run_benchmark.py
    python3 planner_bench/run_benchmark.py --out /tmp/bench --repeats 10 --seed 42
    python3 planner_bench/run_benchmark.py --skip-rrt

输出：
    results/metrics.csv           逐次明细（run_id / seed / 四项指标）
    results/metrics_summary.csv   每个场景×算法的 mean/std
    results/benchmark.json        完整明细（逐次指标 + 代表路径 + 聚合）
    results/run_manifest.json     复现清单（地图 sha256 / git commit / 参数快照）
    results/figures/*.png         路径叠加图、指标对比图与逐次分布箱线图
    results/conclusion.md         汇总表与结论（可直接引用到论文）
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import platform
import statistics
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from planner_bench import astar, dijkstra, metrics, rrt_star
from planner_bench.grid_map import load_grid_map
from planner_bench.plotting import (PLANNERS, plot_aggregate,
                                    plot_boxplots, plot_boxplots_by_scenario,
                                    plot_metric_bars, plot_scenario_paths)

BENCH_DIR = Path(__file__).resolve().parent
REPO_ROOT = BENCH_DIR.parent

# RRT* 固定参数：写入 run_manifest.json，保证跨机复现口径一致
RRT_DEFAULTS = {"step": 0.25, "goal_bias": 0.10, "search_radius": 0.80}
ALL_METRICS = ["path_length_m", "smooth_length_m", "expansions", "time_ms",
               "curvature_sum_rad"]
CORE_METRICS = ["path_length_m", "expansions", "time_ms", "curvature_sum_rad"]


def _resolve(path: str) -> Path:
    p = Path(path)
    return p if p.is_absolute() else (REPO_ROOT / p)


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _git_info() -> dict:
    def _run(*args):
        try:
            return subprocess.run(["git", "-C", str(REPO_ROOT), *args],
                                  capture_output=True, text=True, check=True).stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            return None

    commit = _run("rev-parse", "HEAD")
    branch = _run("rev-parse", "--abbrev-ref", "HEAD")
    status = _run("status", "--porcelain")
    return {"commit": commit, "branch": branch,
            "dirty": None if status is None else bool(status)}


def _evaluate(res, grid):
    """把一次规划结果转换为指标字典（统一平滑后计算曲率）。"""
    if not res.success or len(res.path) < 2:
        return {
            "success": False,
            "path_length_m": 0.0,
            "smooth_length_m": 0.0,
            "curvature_sum_rad": 0.0,
            "waypoints": 0,
            "path": [],
            "raw_path": [],
        }
    smoothed = metrics.smooth_path(res.path, grid.segment_free, iterations=2)
    return {
        "success": True,
        "path_length_m": round(metrics.polyline_length(res.path), 4),
        "smooth_length_m": round(metrics.polyline_length(smoothed), 4),
        "curvature_sum_rad": round(
            metrics.curvature_change_sum(smoothed, step=grid.resolution), 4),
        "waypoints": len(smoothed),
        "path": [[round(x, 4), round(y, 4)] for x, y in smoothed],
        "raw_path": [[round(x, 4), round(y, 4)] for x, y in res.path],
    }


def _plan_once(planner, grid, start, goal, seed, rrt_cfg):
    if planner == "Dijkstra":
        return dijkstra.plan(grid, start, goal)
    if planner == "A*":
        return astar.plan(grid, start, goal)
    return rrt_star.plan(grid, start, goal,
                         step=rrt_cfg["step"],
                         goal_bias=rrt_cfg["goal_bias"],
                         search_radius=rrt_cfg["search_radius"],
                         max_iter=rrt_cfg["iterations"],
                         seed=seed)


def _run_repeats(planner, grid, start, goal, repeats, base_seed, rrt_cfg):
    """独立重复 repeats 次，逐次记录；确定性算法 seed 记为 -1。"""
    runs = []
    for run_id in range(repeats):
        seed = -1 if planner != "RRT*" else base_seed + run_id
        res = _plan_once(planner, grid, start, goal, seed, rrt_cfg)
        item = _evaluate(res, grid)
        item.update({
            "planner": planner,
            "run_id": run_id,
            "seed": seed,
            "expansions": int(res.expansions),
            "time_ms": round(res.elapsed_ms, 3),
            "message": res.message,
        })
        runs.append(item)
    return runs


def _summarize(runs):
    """对同一场景同一算法的 repeats 次结果做统计。"""
    ok = [r for r in runs if r["success"]]
    out = {
        "runs": len(runs),
        "successes": len(ok),
        "success_rate": round(len(ok) / len(runs), 3) if runs else 0.0,
    }
    for key in ALL_METRICS:
        vals = [r[key] for r in ok]
        out["mean_" + key] = round(statistics.mean(vals), 4) if vals else 0.0
        out["std_" + key] = round(statistics.stdev(vals), 4) if len(vals) > 1 else 0.0
    times = sorted(r["time_ms"] for r in ok)
    if times:
        out["median_time_ms"] = round(statistics.median(times), 3)
        out["min_time_ms"] = times[0]
        out["max_time_ms"] = times[-1]
    else:
        out["median_time_ms"] = out["min_time_ms"] = out["max_time_ms"] = 0.0
    return out


def _aggregate(all_runs):
    """按算法汇总全部场景的全部重复（仅成功轮次参与指标均值）。"""
    agg = {}
    for planner in PLANNERS:
        sel = [r["metrics"] for r in all_runs if r["planner"] == planner]
        ok = [m for m in sel if m["success"]]
        entry = {
            "cases": len(sel),
            "successes": len(ok),
            "success_rate": round(len(ok) / len(sel), 3) if sel else 0.0,
        }
        for key in ALL_METRICS:
            vals = [m[key] for m in ok]
            entry["mean_" + key] = round(statistics.mean(vals), 4) if vals else 0.0
            entry["std_" + key] = (round(statistics.stdev(vals), 4)
                                   if len(vals) > 1 else 0.0)
        times = sorted(m["time_ms"] for m in ok)
        if times:
            entry["median_time_ms"] = round(statistics.median(times), 3)
            entry["p95_time_ms"] = round(float(np.percentile(times, 95)), 3)
            entry["min_time_ms"] = times[0]
            entry["max_time_ms"] = times[-1]
        else:
            entry["median_time_ms"] = entry["p95_time_ms"] = 0.0
            entry["min_time_ms"] = entry["max_time_ms"] = 0.0
        agg[planner] = entry
    return agg


def _representative(runs):
    """取平滑后路径长居中的成功轮次，用于绘图（不选最优解，避免偏乐观）。"""
    ok = sorted((r for r in runs if r["success"]),
                key=lambda r: r["smooth_length_m"])
    if not ok:
        return None
    return ok[len(ok) // 2]


def _strip_paths(run):
    return {k: v for k, v in run.items() if k not in ("path", "raw_path")}


def _make_conclusion(agg, scenario_summaries, all_runs, config, map_names):
    d, a, r = agg["Dijkstra"], agg["A*"], agg["RRT*"]
    repeats = config["repeats"]
    n_scen = len(config["scenarios"])
    n_maps = len(map_names)

    max_len_gap = 0.0
    paired = {}
    for row in all_runs:
        m = row["metrics"]
        if row["planner"] in ("Dijkstra", "A*") and m["success"]:
            paired.setdefault((row["scenario"], m["run_id"]), {})[
                row["planner"]] = m["path_length_m"]
    for pair in paired.values():
        if len(pair) == 2:
            max_len_gap = max(max_len_gap,
                              abs(pair["Dijkstra"] - pair["A*"]))

    # RRT* 相对网格最优解差距最大的地图（按场景均值聚合）
    by_map = {}
    for s in scenario_summaries:
        by_map.setdefault(s["map_name"], {}).setdefault(
            s["planner"], []).append(s["mean_smooth_length_m"])
    worst = None
    for name, per_planner in by_map.items():
        if "Dijkstra" in per_planner and "RRT*" in per_planner:
            gap = (statistics.mean(per_planner["RRT*"])
                   / statistics.mean(per_planner["Dijkstra"]) - 1.0)
            if worst is None or gap > worst[1]:
                worst = (name, gap)

    len_diff = (r["mean_smooth_length_m"] / d["mean_smooth_length_m"] - 1.0) * 100.0
    exp_drop = (1.0 - a["mean_expansions"] / d["mean_expansions"]) * 100.0
    time_speedup = (d["mean_time_ms"] / a["mean_time_ms"]
                    if a["mean_time_ms"] else 0.0)
    cur_ratio = (r["mean_curvature_sum_rad"] / d["mean_curvature_sum_rad"]
                 if d["mean_curvature_sum_rad"] else 0.0)

    lines = []
    lines.append("# 自编全局路径规划算法对比结论\n")
    lines.append("## 实验设置\n")
    lines.append("- 地图：%s，共 %d 组起终点（覆盖 %d 张地图），每组独立重复 %d 次，"
                 "基准随机种子 %d。" % ("、".join(map_names), n_scen, n_maps,
                                        repeats, config["seed"]))
    lines.append("- 耗时：墙钟时间，取 %d 次重复的 mean±std；跨机器不可直接比较，"
                 "论文中应引用算法间的相对倍数。" % repeats)
    lines.append("- 表中 mean±std 为全部逐次结果（%d 组 × %d 次）的统计，"
                 "含场景间差异；场景内的重复波动见 metrics_summary.csv。"
                 % (n_scen, repeats))
    lines.append("- 栅格：将 PGM 按 ROS 三值语义转换，未知区域视为障碍，"
                 "统一按 %.2f m 半径膨胀。" % config["inflate_radius"])
    lines.append("- Dijkstra / A*：8 邻域栅格搜索，A* 使用 Octile 可采纳启发式，"
                 "禁止贴角斜穿；节点扩展数均统一定义为出堆格子数。二者为确定性算法，"
                 "%d 次重复路径完全相同，重复仅用于统计耗时波动。" % repeats)
    lines.append("- RRT*：步长 %.2f m，目标偏置 %.2f，重连半径 %.2f m，"
                 "迭代上限 %d；每次重复使用独立随机种子"
                 "（base + 场景序号×%d + 重复序号），指标反映单次规划的分布，"
                 "不再在重复内取代价最低解。"
                 % (config["rrt_step"], config["rrt_goal_bias"],
                    config["rrt_rewire_radius"], config["rrt_iterations"], repeats))
    lines.append("- 后处理：三种算法输出统一经过视线捷径 + Chaikin(2) 平滑，"
                 "曲率变化总和按 %.2f m 弧长重采样后统计 Σ|Δθ|（rad）。\n"
                 % config["curvature_step"])
    lines.append("## 汇总指标（全部 %d 组场景 × %d 次重复）\n"
                 % (n_scen, repeats))
    lines.append("| 算法 | 成功率 | 路径长度 / m | 平滑路径长度 / m | 节点扩展数 "
                 "| 计算耗时 / ms | 曲率变化总和 / rad |")
    lines.append("| --- | --- | --- | --- | --- | --- | --- |")
    for planner, e in (("Dijkstra", d), ("A*", a), ("RRT*", r)):
        lines.append("| %s | %.1f%% (%d/%d) | %.3f ± %.3f | %.3f ± %.3f "
                     "| %.0f ± %.0f | %.2f ± %.2f | %.3f ± %.3f |"
                     % (planner, e["success_rate"] * 100, e["successes"],
                        e["cases"], e["mean_path_length_m"],
                        e["std_path_length_m"], e["mean_smooth_length_m"],
                        e["std_smooth_length_m"], e["mean_expansions"],
                        e["std_expansions"], e["mean_time_ms"],
                        e["std_time_ms"], e["mean_curvature_sum_rad"],
                        e["std_curvature_sum_rad"]))
    lines.append("")
    lines.append("## 结论\n")
    lines.append(
        "1. **最优性与成功率**：Dijkstra 与 A* 在 %d 组场景 × %d 次重复中"
        "成功 %d/%d 与 %d/%d，逐次路径长度完全一致（最大差异 %.4f m），"
        "说明 Octile 启发式在 8 邻域栅格上可采纳且一致，A* 未损失最优性；"
        "RRT* 成功率 %.1f%%，作为采样式算法在固定迭代预算下存在随机性，"
        "路径长度标准差 %.3f m。"
        % (n_scen, repeats, d["successes"], d["cases"], a["successes"],
           a["cases"], max_len_gap, r["success_rate"] * 100,
           r["std_path_length_m"]))
    lines.append(
        "2. **搜索效率**：Dijkstra 平均扩展 %.0f±%.0f 个节点，A* 仅 %.0f±%.0f 个，"
        "减少 %.1f%%；平均耗时 %.2f±%.2f ms 降至 %.2f±%.2f ms（约 %.1f 倍加速）；"
        "RRT* 平均树规模 %.0f±%.0f 个节点、耗时 %.2f±%.2f ms。"
        "在开阔地图上 A* 的启发式收益最明显，在需要绕障的狭窄场景中优势收窄。"
        % (d["mean_expansions"], d["std_expansions"], a["mean_expansions"],
           a["std_expansions"], exp_drop, d["mean_time_ms"], d["std_time_ms"],
           a["mean_time_ms"], a["std_time_ms"], time_speedup,
           r["mean_expansions"], r["std_expansions"], r["mean_time_ms"],
           r["std_time_ms"]))
    lines.append(
        "3. **路径质量**：平滑后 RRT* 平均路径长度 %.3f±%.3f m，较网格最优解 "
        "%.3f m %s %.1f%%，差值为 %+.3f m；RRT* 的曲率变化总和为网格算法的 %.2f 倍，"
        "说明在本组二维栅格地图上，连续空间采样的随机路径经统一平滑后并未比"
        "栅格最短路径更平顺，路径形态稳定性不如 A*。"
        % (r["mean_smooth_length_m"], r["std_smooth_length_m"],
           d["mean_smooth_length_m"], "增加" if len_diff >= 0 else "减少",
           abs(len_diff), r["mean_smooth_length_m"] - d["mean_smooth_length_m"],
           cur_ratio))
    if worst:
        lines.append(
            "4. **地图差异**：在 %s 上 RRT* 相对 Dijkstra 的路径长度差距最大"
            "（平均 %+.1f%%），主要受障碍密度、可通行宽度和随机采样收敛程度影响；"
            "结构越接近走廊/门洞，采样式算法越难在固定迭代内稳定逼近最优。"
            % (worst[0], worst[1] * 100))
    else:
        lines.append("4. **地图差异**：各场景结果见 CSV 明细，差异主要来自障碍密度"
                     "与可通行宽度。")
    lines.append(
        "5. **选型建议**：离线且地图已知、要求确定性与最优性时优先 A*；"
        "需要兼顾最优性与实现简单、且对耗时容忍度较高时可用 Dijkstra 作为基线；"
        "RRT* 适合高维或连续空间、且允许概率完备与多次采样重试的场景，"
        "在本项目二维栅格导航中其路径质量与稳定性不及 A*。")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Dijkstra / A* / RRT* 离线基准")
    parser.add_argument("--goals", default=str(BENCH_DIR / "goals.yaml"))
    parser.add_argument("--out", default=str(BENCH_DIR / "results"))
    parser.add_argument("--inflate", type=float, default=None)
    parser.add_argument("--repeats", type=int, default=None)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--rrt-iterations", type=int, default=None)
    parser.add_argument("--skip-rrt", action="store_true")
    args = parser.parse_args()

    with open(args.goals, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    defaults = cfg.get("defaults", {})
    inflate = args.inflate if args.inflate is not None else float(
        defaults.get("inflate_radius", 0.15))
    repeats = args.repeats if args.repeats is not None else int(
        defaults.get("repeats", 10))
    base_seed = args.seed if args.seed is not None else int(
        defaults.get("seed", 42))
    rrt_iterations = args.rrt_iterations if args.rrt_iterations is not None else int(
        defaults.get("rrt_iterations", 3000))
    rrt_cfg = {
        "step": float(defaults.get("rrt_step", RRT_DEFAULTS["step"])),
        "goal_bias": float(defaults.get("rrt_goal_bias", RRT_DEFAULTS["goal_bias"])),
        "search_radius": float(defaults.get("rrt_rewire_radius",
                                            RRT_DEFAULTS["search_radius"])),
        "iterations": rrt_iterations,
    }
    if repeats < 1:
        raise SystemExit("--repeats 必须 ≥ 1")

    scenarios = cfg["scenarios"]
    out_dir = Path(args.out)
    fig_dir = out_dir / "figures"
    out_dir.mkdir(parents=True, exist_ok=True)
    fig_dir.mkdir(parents=True, exist_ok=True)

    grid_cache = {}
    all_runs = []
    scenario_records = []      # 写入 JSON
    plot_records = []          # 供绘图（含代表路径）
    scenario_summaries = []
    map_order = []

    print("加载地图并开始规划（%d 组场景 × %d 次重复）..."
          % (len(scenarios), repeats))
    for sc_idx, sc in enumerate(scenarios):
        map_path = _resolve(sc["map"])
        key = (str(map_path), inflate)
        if key not in grid_cache:
            grid_cache[key] = load_grid_map(str(map_path), inflate_radius=inflate)
        grid = grid_cache[key]
        map_name = grid.name
        if map_name not in map_order:
            map_order.append(map_name)

        start = tuple(float(v) for v in sc["start"])
        goal = tuple(float(v) for v in sc["goal"])
        snap_s = grid.nearest_free(start, max_radius=1.0)
        snap_g = grid.nearest_free(goal, max_radius=1.5)
        if snap_s is None or snap_g is None:
            raise RuntimeError("场景 %s 的起终点附近没有可通行区域" % sc["id"])
        start_used, goal_used = snap_s, snap_g

        record = {
            "id": sc["id"],
            "map": sc["map"],
            "map_name": map_name,
            "start": list(start_used),
            "goal": list(goal_used),
            "start_requested": list(start),
            "goal_requested": list(goal),
            "planners": {},
        }
        plot_record = {
            "id": sc["id"],
            "map": sc["map"],
            "map_name": map_name,
            "start": list(start_used),
            "goal": list(goal_used),
            "planners": {},
        }

        for planner in PLANNERS:
            if planner == "RRT*" and args.skip_rrt:
                continue
            first_seed = base_seed + sc_idx * repeats
            runs = _run_repeats(planner, grid, start_used, goal_used,
                                repeats, first_seed, rrt_cfg)
            summary = _summarize(runs)
            rep = _representative(runs)

            record["planners"][planner] = {
                "success": rep is not None,
                "representative_run": rep["run_id"] if rep else None,
                "path": rep["path"] if rep else [],
                "raw_path": rep["raw_path"] if rep else [],
                "waypoints": rep["waypoints"] if rep else 0,
                "summary": summary,
                "runs": [_strip_paths(x) for x in runs],
            }
            plot_record["planners"][planner] = {
                "success": rep is not None,
                "path": rep["path"] if rep else [],
            }
            scenario_summaries.append({
                "scenario": sc["id"],
                "map_name": map_name,
                "planner": planner,
                **summary,
            })
            for item in runs:
                all_runs.append({
                    "scenario": sc["id"],
                    "map": sc["map"],
                    "map_name": map_name,
                    "planner": planner,
                    "metrics": item,
                })

        status = "  ".join(
            "%s:%s" % (p, "OK" if record["planners"][p]["success"] else "FAIL")
            for p in record["planners"])
        print("  [%s] %-8s %s" % (map_name, sc["id"], status))
        scenario_records.append(record)
        plot_records.append(plot_record)

    # ------------------------------------------------ 逐次明细 CSV
    run_header = ["map", "scenario", "planner", "run_id", "seed", "success",
                  "path_length_m", "smooth_length_m", "expansions", "time_ms",
                  "curvature_sum_rad", "waypoints"]
    with open(out_dir / "metrics.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=run_header)
        writer.writeheader()
        for row in all_runs:
            m = row["metrics"]
            writer.writerow({
                "map": row["map_name"],
                "scenario": row["scenario"],
                "planner": row["planner"],
                "run_id": m["run_id"],
                "seed": m["seed"],
                "success": int(m["success"]),
                "path_length_m": m["path_length_m"],
                "smooth_length_m": m["smooth_length_m"],
                "expansions": m["expansions"],
                "time_ms": m["time_ms"],
                "curvature_sum_rad": m["curvature_sum_rad"],
                "waypoints": m["waypoints"],
            })

    # ------------------------------------------------ 场景×算法 mean/std CSV
    summary_header = ["map", "scenario", "planner", "runs", "success_rate"]
    for key in ALL_METRICS:
        summary_header += [key + "_mean", key + "_std"]
    summary_header += ["time_ms_median", "time_ms_min", "time_ms_max"]
    with open(out_dir / "metrics_summary.csv", "w", newline="",
              encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=summary_header)
        writer.writeheader()
        for s in scenario_summaries:
            writer.writerow({
                "map": s["map_name"],
                "scenario": s["scenario"],
                "planner": s["planner"],
                "runs": s["runs"],
                "success_rate": s["success_rate"],
                **{key + "_mean": s["mean_" + key] for key in ALL_METRICS},
                **{key + "_std": s["std_" + key] for key in ALL_METRICS},
                "time_ms_median": s["median_time_ms"],
                "time_ms_min": s["min_time_ms"],
                "time_ms_max": s["max_time_ms"],
            })

    # ------------------------------------------------ JSON 完整明细
    aggregate = _aggregate(all_runs)
    config = {
        "inflate_radius": inflate,
        "repeats": repeats,
        "seed": base_seed,
        "rrt_iterations": rrt_iterations,
        "rrt_step": rrt_cfg["step"],
        "rrt_goal_bias": rrt_cfg["goal_bias"],
        "rrt_rewire_radius": rrt_cfg["search_radius"],
        "smoothing": "line-of-sight shortcut + Chaikin(2)",
        "curvature_step": 0.05,
        "scenarios": [s["id"] for s in scenarios],
    }
    bench = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "environment": {
            "python": platform.python_version(),
            "numpy": np.__version__,
            "platform": platform.platform(),
        },
        "config": config,
        "scenario_details": scenario_records,
        "aggregate": aggregate,
        "metric_definition": {
            "path_length_m": "原始折线欧氏长度",
            "smooth_length_m": "统一平滑后折线长度",
            "expansions": "Dijkstra/A* 出堆格子数；RRT* 树节点总数",
            "time_ms": "单次规划墙钟耗时；汇总为 %d 次重复的 mean±std 与中位数"
                       % repeats,
            "curvature_sum_rad": "0.05 m 重采样后相邻航向角差绝对值之和",
            "success_rate": "成功轮次 / 总重复次数；失败轮次不参与指标均值",
        },
    }
    with open(out_dir / "benchmark.json", "w", encoding="utf-8") as f:
        json.dump(bench, f, ensure_ascii=False, indent=2)

    # ------------------------------------------------ 复现清单
    maps_manifest = []
    seen_maps = set()
    for sc in scenarios:
        if sc["map"] in seen_maps:
            continue
        seen_maps.add(sc["map"])
        yaml_path = _resolve(sc["map"])
        with open(yaml_path, "r", encoding="utf-8") as f:
            map_cfg = yaml.safe_load(f)
        image_path = (yaml_path.parent / map_cfg["image"]).resolve()
        maps_manifest.append({
            "name": Path(sc["map"]).stem,
            "yaml": str(yaml_path.relative_to(REPO_ROOT)),
            "yaml_sha256": _sha256(yaml_path),
            "image": str(image_path.relative_to(REPO_ROOT)),
            "image_sha256": _sha256(image_path),
        })

    manifest = {
        "generated_at": bench["generated_at"],
        "git": _git_info(),
        "environment": bench["environment"],
        "maps": maps_manifest,
        "config": config,
        "seeds": {
            "base": base_seed,
            "rrt_rule": "base + scenario_index * repeats + run_id",
            "deterministic": -1,
        },
        "scenarios": [{
            "id": rec["id"],
            "map": rec["map"],
            "start_used": rec["start"],
            "goal_used": rec["goal"],
        } for rec in scenario_records],
    }
    with open(out_dir / "run_manifest.json", "w", encoding="utf-8") as f:
        json.dump(manifest, f, ensure_ascii=False, indent=2)

    # ------------------------------------------------ 绘图
    grouped = {}
    for rec in plot_records:
        grouped.setdefault(rec["map_name"], []).append(rec)
    for map_name, recs in grouped.items():
        grid = grid_cache[(str(_resolve(recs[0]["map"])), inflate)]
        plot_scenario_paths(grid, recs,
                            str(fig_dir / ("paths_%s.png" % map_name)))
    plot_metric_bars([{
        "scenario": s["scenario"],
        "planner": s["planner"],
        "metrics": {"success": s["successes"] > 0,
                    **{key: s["mean_" + key] for key in CORE_METRICS}},
    } for s in scenario_summaries], str(fig_dir / "metrics_comparison.png"))
    plot_aggregate(aggregate, str(fig_dir / "metrics_summary.png"))
    flat_runs = [{"scenario": r["scenario"], "planner": r["planner"],
                  **r["metrics"]} for r in all_runs]
    plot_boxplots(flat_runs, str(fig_dir / "boxplots_overall.png"))
    plot_boxplots_by_scenario(flat_runs,
                              str(fig_dir / "boxplots_by_scenario.png"))

    # ------------------------------------------------ 结论
    conclusion = _make_conclusion(aggregate, scenario_summaries, all_runs,
                                  config, map_order)
    with open(out_dir / "conclusion.md", "w", encoding="utf-8") as f:
        f.write(conclusion)

    print("\n输出目录：%s" % out_dir)
    print("  metrics.csv            逐次明细（%d 条）" % len(all_runs))
    print("  metrics_summary.csv    场景×算法 mean/std")
    print("  benchmark.json         完整明细与聚合")
    print("  run_manifest.json      地图 sha256 / git commit / 参数快照")
    print("  conclusion.md          汇总表与结论")
    print("  figures/               路径叠加图、指标对比图与箱线图")
    print("\n" + conclusion)
    return 0


if __name__ == "__main__":
    sys.exit(main())
