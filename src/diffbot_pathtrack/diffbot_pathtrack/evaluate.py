"""结果汇总：CSV / JSON / 中文报告。"""

from __future__ import annotations

import csv
import json
import statistics
from typing import Dict, Iterable, List, Sequence

import numpy as np

SMOOTH_FIELDS = [
    "scenario", "planner", "map", "stage",
    "length_m", "length_delta_pct", "curvature_sum_rad", "max_curvature_1_m",
    "c1_max_jump_deg", "c2_max_jump_1_m",
    "deviation_mean_m", "deviation_max_m", "deviation_raw_max_m",
    "min_clearance_inflated_m", "min_clearance_raw_m",
    "endpoint_error_m", "feasible", "params", "message",
]

TRACK_FIELDS = [
    "scenario", "planner", "map", "reference", "offset_m",
    "success", "time_s", "travel_m",
    "e_y_rms_m", "e_y_max_m", "straight_e_y_rms_m", "straight_e_y_max_m",
    "straight_ratio", "e_theta_rms_deg", "e_theta_max_deg",
    "v_mean_m_s", "v_max_m_s", "lookahead_mean_m",
    "final_pos_err_m", "final_heading_err_deg",
]

STAGE_LABEL = {"raw": "原始栅格路径", "nodes": "视线捷径",
               "bezier": "三次贝塞尔", "bspline": "三次 B 样条"}


def smoothing_row(scenario: str, planner: str, map_name: str, stage: str,
                  metrics: Dict[str, float], raw_length: float,
                  feasible: bool, params: dict, message: str) -> Dict:
    return {
        "scenario": scenario, "planner": planner, "map": map_name, "stage": stage,
        "length_m": round(metrics["length_m"], 4),
        "length_delta_pct": round(
            (metrics["length_m"] / raw_length - 1.0) * 100.0, 3)
        if raw_length > 0 else 0.0,
        "curvature_sum_rad": round(metrics["curvature_sum_rad"], 4),
        "max_curvature_1_m": round(metrics["max_curvature_1_m"], 4),
        "c1_max_jump_deg": round(metrics["c1_max_jump_deg"], 3),
        "c2_max_jump_1_m": round(metrics["c2_max_jump_1_m"], 4),
        "deviation_mean_m": round(metrics["deviation_mean_m"], 4),
        "deviation_max_m": round(metrics["deviation_max_m"], 4),
        "deviation_raw_max_m": round(metrics["deviation_raw_max_m"], 4),
        "min_clearance_inflated_m": round(metrics["min_clearance_inflated_m"], 4),
        "min_clearance_raw_m": round(metrics["min_clearance_raw_m"], 4),
        "endpoint_error_m": round(metrics["endpoint_error_m"], 6),
        "feasible": int(feasible),
        "params": json.dumps({k: round(v, 4) for k, v in (params or {}).items()},
                             ensure_ascii=False),
        "message": message,
    }


def tracking_row(scenario: str, planner: str, map_name: str, reference: str,
                 offset: float, stats: Dict[str, float]) -> Dict:
    row = {"scenario": scenario, "planner": planner, "map": map_name,
           "reference": reference, "offset_m": round(float(offset), 4)}
    for key in TRACK_FIELDS[5:]:
        row[key] = round(float(stats.get(key, 0.0)), 4)
    return row


def write_csv(path: str, rows: Sequence[Dict], fields: Sequence[str]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(fields), extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def _mean(values: Iterable[float]) -> float:
    vals = [float(v) for v in values]
    return float(statistics.mean(vals)) if vals else 0.0


def _median(values: Iterable[float]) -> float:
    vals = [float(v) for v in values]
    return float(statistics.median(vals)) if vals else 0.0


def _p90(values: Iterable[float]) -> float:
    vals = [float(v) for v in values]
    return float(np.percentile(vals, 90)) if vals else 0.0


def aggregate_smoothing(rows: Sequence[Dict]) -> Dict[str, Dict[str, float]]:
    """按阶段（raw / nodes / bezier / bspline）汇总，30 条路径等权。

    曲率类指标分布长尾（贴障碎段会把角点曲率推到几十 1/m），
    因此同时给出中位数与 P90，报告表格用中位数。
    """
    out = {}
    for stage in ("raw", "nodes", "bezier", "bspline"):
        sel = [r for r in rows if r["stage"] == stage]
        if not sel:
            continue
        out[stage] = {
            "n": len(sel),
            "length_m": _mean(r["length_m"] for r in sel),
            "length_delta_pct": _mean(r["length_delta_pct"] for r in sel),
            "curvature_sum_rad": _mean(r["curvature_sum_rad"] for r in sel),
            "max_curvature_1_m": _median(r["max_curvature_1_m"] for r in sel),
            "max_curvature_p90": _p90(r["max_curvature_1_m"] for r in sel),
            "c1_max_jump_deg": _median(r["c1_max_jump_deg"] for r in sel),
            "c2_max_jump_1_m": _median(r["c2_max_jump_1_m"] for r in sel),
            "deviation_max_m": _mean(r["deviation_max_m"] for r in sel),
            "deviation_raw_max_m": _mean(r["deviation_raw_max_m"] for r in sel),
            "min_clearance_inflated_m": _mean(
                r["min_clearance_inflated_m"] for r in sel),
            "min_clearance_raw_m": _mean(
                r["min_clearance_raw_m"] for r in sel),
            "endpoint_error_m": _mean(r["endpoint_error_m"] for r in sel),
            "feasible_rate": _mean(r["feasible"] for r in sel),
            "collision_fail": sum(
                1 for r in sel if not r["feasible"] and
                "collision" in r["message"]),
            "curvature_fail": sum(
                1 for r in sel if not r["feasible"] and
                "max_curvature" in r["message"]),
            "deviation_fail": sum(
                1 for r in sel if not r["feasible"] and
                "deviation" in r["message"]),
        }
    return out


def aggregate_tracking(rows: Sequence[Dict]) -> Dict[str, Dict[str, float]]:
    out = {}
    for ref in ("raw", "nodes", "bezier", "bspline"):
        sel = [r for r in rows if r["reference"] == ref]
        if not sel:
            continue
        out[ref] = {
            "n": len(sel),
            "success_rate": _mean(r["success"] for r in sel),
            "e_y_rms_m": _mean(r["e_y_rms_m"] for r in sel),
            "e_y_max_med_m": _median(r["e_y_max_m"] for r in sel),
            "e_y_max_p90_m": _p90(r["e_y_max_m"] for r in sel),
            "e_y_max_worst_m": max(r["e_y_max_m"] for r in sel),
            "straight_e_y_max_m": _p90(r["straight_e_y_max_m"] for r in sel),
            "straight_ok_rate": _mean(
                1.0 if r["straight_e_y_max_m"] <= 0.10 else 0.0 for r in sel),
            "e_theta_rms_deg": _mean(r["e_theta_rms_deg"] for r in sel),
            "e_theta_max_deg": _p90(r["e_theta_max_deg"] for r in sel),
            "v_mean_m_s": _mean(r["v_mean_m_s"] for r in sel),
            "v_max_m_s": max(r["v_max_m_s"] for r in sel),
            "time_s": _mean(r["time_s"] for r in sel),
            "travel_m": _mean(r["travel_m"] for r in sel),
            "final_pos_err_m": _mean(r["final_pos_err_m"] for r in sel),
            "final_heading_err_deg": _mean(r["final_heading_err_deg"] for r in sel),
        }
    return out


def build_report(smooth_agg: Dict[str, Dict[str, float]],
                 track_agg: Dict[str, Dict[str, float]],
                 smooth_rows: Sequence[Dict], track_rows: Sequence[Dict],
                 config: dict, meta: Dict[str, str]) -> str:
    n_path = len({(r["scenario"], r["planner"]) for r in smooth_rows})
    n_scen = len({r["scenario"] for r in smooth_rows})
    n_map = len({r["map"] for r in smooth_rows})
    n_track = len(track_rows)
    b, s = smooth_agg["bezier"], smooth_agg["bspline"]
    nodes = smooth_agg["nodes"]
    raw = smooth_agg["raw"]
    tb, ts = track_agg["bezier"], track_agg["bspline"]
    tn, tr = track_agg["nodes"], track_agg["raw"]

    b_fail = [r for r in smooth_rows if r["stage"] == "bezier" and not r["feasible"]]
    s_fail = [r for r in smooth_rows if r["stage"] == "bspline" and not r["feasible"]]
    worst_b = max((r for r in smooth_rows if r["stage"] == "bezier"),
                  key=lambda r: r["max_curvature_1_m"])
    worst_track = max(track_rows, key=lambda r: r["e_y_max_m"])
    best_track = min(track_rows, key=lambda r: r["e_y_max_m"])

    L: List[str] = []
    L.append("# 任务 7：路径平滑（贝塞尔 / B 样条）与纯跟踪评估\n")
    L.append("## 1. 实验设置\n")
    L.append("- 输入：`planner_bench/results/benchmark.json` 中已入库的 %d 组起终点 × "
             "3 种全局规划器（Dijkstra / A* / RRT*）的 `raw_path` 离散栅格路径点，"
             "覆盖 %d 张地图、共 %d 条路径。" % (n_scen, n_map, n_path))
    L.append("- 输入指纹：benchmark.json sha256 `%s...`，生成时间 %s；"
             "本实验只读该文件，未重新规划、未修改仓库源码与已入库结果。"
             % (meta["bench_sha256"][:16], meta["bench_generated_at"]))
    L.append("- 共享预处理：所有路径先做膨胀栅格上的视线捷径得到折线角点 `nodes`"
             "（碰撞判定用 0.01 m 细采样，并合并间距 < %.2f m 的碎段），"
             "两种平滑器都以同一份 `nodes` 为输入，差异只来自平滑算法本身。"
             % config["smoothing"]["min_node_spacing"])
    L.append("- 约束：最大曲率 %.2f 1/m（最小转弯半径 %.2f m）、相对输入折线最大偏离 "
             "%.2f m、膨胀栅格内无碰撞；候选参数穷举后取可行解中最大曲率最小者。"
             % (config["smoothing"]["max_curvature"],
                config["smoothing"]["min_turning_radius"],
                config["smoothing"]["max_deviation"]))
    L.append("- 跟踪：纯跟踪控制器，前视距离 `Ld = clip(%.2f + %.2f·v, %.2f, %.2f)`，"
             "并按 `1/(1+%.2f·|κ|)` 随曲率收紧；最高车速 %.2f m/s、最大加速度 "
             "%.2f m/s²、最大减速度 %.2f m/s²、最大偏航角速度 %.2f rad/s，"
             "含速度/角速度一阶滞后（τ = %.2f / %.2f s）。"
             % (config["tracking"]["lookahead_base"],
                config["tracking"]["lookahead_gain"],
                config["tracking"]["lookahead_min"],
                config["tracking"]["lookahead_max"],
                config["tracking"]["curvature_gain"],
                config["vehicle"]["max_speed"],
                config["vehicle"]["max_accel"],
                config["vehicle"]["max_decel"],
                config["vehicle"]["max_yaw_rate"],
                config["tracking"]["tau_v"], config["tracking"]["tau_w"]))
    L.append("- 初始位姿横向偏移取 %s m 三档，共 %d 次跟踪仿真；"
             "仿真为理想定位、无噪声的确定性差速运动学模型，输出只反映控制律与"
             "参考路径几何的影响。\n"
             % (config["tracking"]["lateral_offsets"], n_track))

    L.append("## 2. 平滑指标（%d 条路径等权）\n" % n_path)
    L.append("| 阶段 | 长度 / m | 长度变化 | 曲率变化总和 / rad | 最大曲率中位数 / (1/m) "
             "| C1 跳变中位数 / (°/cm) | C2 跳变中位数 / (1/(m·cm)) "
             "| 偏离自身输入 / m | 最小净空(膨胀) / m | 可行率 |")
    L.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for stage in ("raw", "nodes", "bezier", "bspline"):
        if stage not in smooth_agg:
            continue
        a = smooth_agg[stage]
        L.append("| %s | %.3f | %+.2f%% | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f "
                 "| %d/%d |"
                 % (STAGE_LABEL[stage], a["length_m"], a["length_delta_pct"],
                    a["curvature_sum_rad"], a["max_curvature_1_m"],
                    a["c1_max_jump_deg"], a["c2_max_jump_1_m"],
                    a["deviation_max_m"], a["min_clearance_inflated_m"],
                    int(round(a["feasible_rate"] * a["n"])), a["n"]))
    L.append("")
    L.append("口径：C1 连续要求 ≤ 5°/cm（κ ≤ 4 的圆弧约 2.3°/cm），C2 连续要求 "
             "≤ 1.0 /(m·cm)。“偏离自身输入”是相对平滑器输入折线的最大距离（约束值），"
             "“偏离原始栅格”是相对 `raw_path` 的全链路最大距离。"
             "曲率类指标为长尾分布，表中给中位数，P90 见 `summary.json`。\n")
    L.append("失败明细：三次贝塞尔 %d/%d 不可行（碰撞 %d、曲率超限 %d、偏离超限 %d）；"
             "三次 B 样条 %d/%d 不可行（碰撞 %d、曲率超限 %d、偏离超限 %d）。"
             "原始路径本身的最小净空只有 %.3f m，紧贴 0.15 m 膨胀边界，"
             "任何向障碍一侧的平滑都会越界；同时贴障处存在 3~14 cm 碎段，"
             "在 κ ≤ 4 与偏离 ≤ %.2f m 下无法给出合法圆角，这是失败的主因。\n"
             % (len(b_fail), b["n"], b["collision_fail"], b["curvature_fail"],
                b["deviation_fail"], len(s_fail), s["n"], s["collision_fail"],
                s["curvature_fail"], s["deviation_fail"],
                raw["min_clearance_inflated_m"],
                config["smoothing"]["max_deviation"]))

    L.append("## 3. 纯跟踪指标（%d 次仿真）\n" % n_track)
    L.append("| 参考路径 | 成功率 | 横向偏差 RMS / m | 横向偏差中位数 max / m "
             "| 横向偏差 P90 max / m | 直线段达标率(≤0.10 m) | 航向误差 RMS / ° "
             "| 平均速度 / (m/s) | 耗时 / s | 终点误差 / m |")
    L.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for ref in ("raw", "nodes", "bezier", "bspline"):
        if ref not in track_agg:
            continue
        t = track_agg[ref]
        L.append("| %s | %.1f%% | %.4f | %.4f | %.4f | %.1f%% | %.3f | %.3f | %.2f "
                 "| %.4f |"
                 % (STAGE_LABEL[ref], t["success_rate"] * 100, t["e_y_rms_m"],
                    t["e_y_max_med_m"], t["e_y_max_p90_m"],
                    t["straight_ok_rate"] * 100, t["e_theta_rms_deg"],
                    t["v_mean_m_s"], t["time_s"], t["final_pos_err_m"]))
    L.append("")
    L.append("横向偏差为相对所跟踪参考路径最近点的有符号距离；`直线段` 只统计"
             "参考曲率 |κ| < 0.1 且已走过 1.0 m 收敛段的采样点，对应任务书 "
             "≤ 0.10 m 的硬指标；达标率为逐次（10 场景 × 3 算法 × 3 偏移）满足"
             "该指标的比例。\n")

    L.append("## 4. 结论\n")
    L.append("1. **平滑有效性**：原始栅格路径的曲率变化总和为 %.2f rad，经视线捷径降到 "
             "%.2f rad，三次贝塞尔与三次 B 样条分别为 %.2f / %.2f rad；"
             "路径长度相对原始路径变化 %+.2f%% / %+.2f%%，端点误差均 ≤ %.1e m。"
             "曲率变化总和已接近路径本身的累计转向量，继续下降的空间来自减少"
             "捷径折线上的残余拐点；B 样条因插值经过全部控制点，保留了角点附近"
             "的局部摆动，因此该项反而略高于折线。"
             % (raw["curvature_sum_rad"], nodes["curvature_sum_rad"],
                b["curvature_sum_rad"], s["curvature_sum_rad"],
                b["length_delta_pct"], s["length_delta_pct"],
                max(b["endpoint_error_m"], s["endpoint_error_m"])))
    L.append("2. **连续性**：三次 B 样条按构造 C2 连续，C2 跳变中位数 %.4f 1/(m·cm)、"
             "C1 跳变 %.3f °/cm；分段三次贝塞尔只保证 G1，接缝处曲率由 0 跳到有限值，"
             "C2 跳变中位数 %.3f 1/(m·cm)（最差 %.3f），因此只在 C1 意义下连续。"
             % (s["c2_max_jump_1_m"], s["c1_max_jump_deg"],
                b["c2_max_jump_1_m"], worst_b["c2_max_jump_1_m"]))
    L.append("3. **可行性与安全**：贝塞尔/B 样条分别 %d/%d、%d/%d 满足全部约束，"
             "不可行全部由“贴障折线 + 小碎段”导致（碰撞 %d/%d 条、曲率超限 %d/%d 条）。"
             "这印证了任务书“平滑后必须重新做碰撞检测”的提醒：在 0.15 m 膨胀、"
             "路径净空仅 %.3f m 的条件下，平滑会把角点推向障碍。"
             % (int(round(b["feasible_rate"] * b["n"])), b["n"],
                int(round(s["feasible_rate"] * s["n"])), s["n"],
                b["collision_fail"], s["collision_fail"],
                b["curvature_fail"], s["curvature_fail"],
                raw["min_clearance_inflated_m"]))
    L.append("4. **跟踪效果**：跟踪贝塞尔/B 样条路径的横向偏差 RMS 为 %.4f / %.4f m，"
             "视线捷径折线为 %.4f m，原始栅格路径为 %.4f m；横向偏差中位数最大值 "
             "%.4f / %.4f m（折线 %.4f m）。直线段达标率由折线的 %.1f%% 提升到 "
             "%.1f%% / %.1f%%，B 样条最稳定。"
             % (tb["e_y_rms_m"], ts["e_y_rms_m"], tn["e_y_rms_m"],
                tr["e_y_rms_m"], tb["e_y_max_med_m"], ts["e_y_max_med_m"],
                tn["e_y_max_med_m"], tn["straight_ok_rate"] * 100,
                tb["straight_ok_rate"] * 100, ts["straight_ok_rate"] * 100))
    L.append("5. **误差来源**：横向偏差与曲率强相关，最差单次为 %s / %s 跟踪%s"
             "（%.4f m，该参考路径存在 90° 级拐角或其平滑结果不可行），"
             "最好单次为 %s / %s 跟踪%s（%.4f m%s）；90 分位横向偏差为 %.4f m（贝塞尔）"
             "/ %.4f m（B 样条）。按 P90 与达标率评价更符合实际，不宜只看单次最大值。"
             % (worst_track["scenario"], worst_track["planner"],
                STAGE_LABEL[worst_track["reference"]],
                worst_track["e_y_max_m"], best_track["scenario"],
                best_track["planner"], STAGE_LABEL[best_track["reference"]],
                best_track["e_y_max_m"],
                "，该参考路径为单条直线段且初始偏移为 0"
                if best_track["e_y_max_m"] < 1e-6 else "",
                tb["e_y_max_p90_m"], ts["e_y_max_p90_m"]))
    L.append("6. **选型建议**：B 样条曲率连续、C2 平滑、跟踪误差最小，适合离线生成"
             "参考轨迹；分段贝塞尔实现简单、只依赖角点、可在线局部重规划，但接缝处"
             "曲率不连续且对碎段敏感。两者都必须配合碰撞复检与净空约束，"
             "贴障路径建议先做路径外推（增加通行余量）再平滑。\n")
    return "\n".join(L)
