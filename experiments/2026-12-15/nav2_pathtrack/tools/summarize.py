#!/usr/bin/env python3
"""汇总三组闭环实验结果，输出 results/summary.md 与 summary.json。

用法: python3 tools/summarize.py [baseline pp_raw pp_bspline]
"""
import json
import sys
from pathlib import Path

ROOT = Path("/home/hhf/bishe/2026-12-15/nav2_pathtrack")
LABELS = {
    "baseline": "RPP 基线（仓库原参数，原始路径）",
    "pp_raw": "纯跟踪（原始栅格路径）",
    "pp_bspline": "纯跟踪 + B 样条平滑（完整链路）",
}
FIELDS = [
    ("runs", "轮次", None),
    ("success", "成功轮次", None),
    ("success_rate", "成功率", None),
    ("elapsed_sim_s_mean", "平均耗时 (s)", 1),
    ("goal_error_m_mean", "终点误差均值 (m)", 3),
    ("goal_error_m_max", "终点误差最大 (m)", 3),
    ("goal_yaw_err_deg_max", "末朝向差最大 (°)", 1),
    ("ref_length_m_mean", "参考路线长度均值 (m)", 2),
    ("e_y_rms_m_mean", "横向偏差 RMS 均值 (m)", 4),
    ("e_y_max_m_max", "横向偏差最大 (m)", 4),
    ("straight_e_y_max_m_max", "直线段横向偏差最大 (m)", 4),
    ("e_theta_rms_deg_mean", "航向误差 RMS 均值 (°)", 2),
    ("e_theta_max_deg_max", "航向误差最大 (°)", 2),
    ("truth_path_m_mean", "实际路程均值 (m)", 2),
    ("min_static_gap_m_min", "静态最小间距 (m)", 3),
    ("max_speed_m_s_max", "最大线速度 (m/s)", 3),
    ("amcl_err_final_m_mean", "AMCL 终点误差均值 (m)", 3),
    ("moving_ratio_mean", "运动帧占比", 2),
    ("track_runs", "计入跟踪误差轮次", None),
]


AMCL_DIVERGE_M = 20.0    # 仅排除真正的定位发散（>20 m）；13.7 m 量级是换轮瞬态


def _mean(vals):
    vals = [v for v in vals if v is not None]
    return round(sum(vals) / len(vals), 6) if vals else None


def _max(vals):
    vals = [v for v in vals if v is not None]
    return round(max(vals), 6) if vals else None


def derive(d):
    """补充/校正 aggregate：跟踪误差只统计「成功且定位未失效」的轮次。"""
    agg = dict(d["aggregate"])
    runs = d["runs"]
    lens = [r.get("ref_length_m") for r in runs if r.get("ref_length_m")]
    if lens:
        agg["ref_length_m_mean"] = round(sum(lens) / len(lens), 2)
    ratios = [r["moving_samples"] / r["track_samples"] for r in runs
              if r.get("track_samples") and r.get("moving_samples")]
    if ratios:
        agg["moving_ratio_mean"] = round(sum(ratios) / len(ratios), 2)

    # 跟踪误差口径：只统计成功、且参考路线为常规 ~17 m 路线的轮次。
    # 部分轮次规划器会选北侧绕行（参考路线 23~25 m），此时参考路线与控制器实际
    # 跟随的路径不同源，e_y/e_theta 会被放大；三组都在相同轮次出现，剔除后对比更干净。
    clean = [r for r in runs if r.get("success")
             and 15.0 <= (r.get("ref_length_m") or 0.0) <= 20.0
             and (r.get("amcl_err_max_m") or 0.0) <= AMCL_DIVERGE_M]
    agg["track_runs"] = len(clean)
    agg["track_excluded"] = len(runs) - len(clean)
    if clean:
        agg["e_y_rms_m_mean"] = _mean([r.get("e_y_rms_m") for r in clean])
        agg["e_y_max_m_max"] = _max([r.get("e_y_max_m") for r in clean])
        agg["straight_e_y_rms_m_mean"] = _mean(
            [r.get("straight_e_y_rms_m") for r in clean])
        agg["straight_e_y_max_m_max"] = _max(
            [r.get("straight_e_y_max_m") for r in clean])
        agg["e_theta_rms_deg_mean"] = _mean(
            [r.get("e_theta_rms_deg") for r in clean])
        agg["e_theta_max_deg_max"] = _max(
            [r.get("e_theta_max_deg") for r in clean])
        agg["amcl_err_max_m_max"] = _max([r.get("amcl_err_max_m") for r in clean])
    agg["elapsed_sim_s_mean"] = _mean(
        [r.get("elapsed_sim_s") for r in runs if r.get("success")])
    agg["goal_error_m_mean"] = _mean(
        [r.get("goal_error_m") for r in runs if r.get("success")])
    agg["goal_error_m_max"] = _max(
        [r.get("goal_error_m") for r in runs if r.get("success")])
    agg["truth_path_m_mean"] = _mean(
        [r.get("truth_path_m") for r in runs if r.get("success")])
    return agg


def load(tag):
    path = ROOT / ("results/raw/%s.json" % tag)
    if not path.exists():
        return None
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def load_supplement():
    """pp_bspline 以平滑后路径为基准的补充口径（tools/recompute_smoothed_ref.py 产出）。"""
    path = ROOT / "results/raw/pp_bspline_smoothref.json"
    if not path.exists():
        return None
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def supplement_lines(sup, base_agg):
    """生成「平滑后路径口径」补充章节。base_agg 为 pp_bspline 主表聚合值。"""
    a = sup["aggregate"]
    runs = sup["runs"]
    d_rms = None
    if a.get("e_y_rms_m") is not None and a.get("e_y_rms_rawref_m"):
        d_rms = a["e_y_rms_m"] - a["e_y_rms_rawref_m"]
    d_th = None
    if a.get("e_theta_rms_deg") is not None and \
            a.get("e_theta_rms_rawref_deg"):
        d_th = a["e_theta_rms_deg"] - a["e_theta_rms_rawref_deg"]

    def f(v, nd):
        return fmt(v, nd) if v is not None else "-"

    lines = ["", "## 补充口径：pp_bspline 以「平滑后路径」为基准重算", "",
             "主表中 pp_bspline 的 `e_y` / `e_theta` 以**每轮起点规划出的原始栅格"
             "参考路径**为基准；本补充表改用**平滑后参考路径**为基准，对同一批"
             "逐帧真值位姿重算（同样只统计运动帧 |v|>0.03 m/s）。两者之差即"
             "「平滑器主动偏离」对跟踪指标的贡献。", "",
             "口径澄清：原始实验里 `/plan` 由 planner_server 发布，承载的是**原始"
             "栅格路径**；平滑后路径经行为树黑板进入 `FollowPath`，控制器再转发到"
             "`/pathtrack/active_path`，两条路径均未逐帧落盘。因此用与实验完全"
             "相同的 NavFn A* 与 `bspline_smoother`（blocked_cost=170、"
             "max_deviation=0.08 等）从每轮首帧真值位姿离线重建"
             "（见 `scripts/recon_smoothref.launch.py`、"
             "`tools/recompute_smoothed_ref.py`），并以 raw JSON 的 `ref_length_m`"
             "校验重建忠实度。", ""]

    lines += ["| 口径 | e_y RMS (m) | e_y max (m) | e_θ RMS (°) | e_θ max (°) | 轮次 |",
              "| --- | --- | --- | --- | --- | --- |",
              "| 原始栅格参考路径（主表口径） | %s | %s | %s | %s | %s |" % (
                  f(base_agg.get("e_y_rms_m_mean"), 4),
                  f(base_agg.get("e_y_max_m_max"), 4),
                  f(base_agg.get("e_theta_rms_deg_mean"), 2),
                  f(base_agg.get("e_theta_max_deg_max"), 2),
                  f(base_agg.get("track_runs"), None)),
              "| 原始栅格参考路径（重建忠实子集，对照） | %s | %s | %s | %s | %s |" % (
                  f(a.get("e_y_rms_rawref_m"), 4), "-",
                  f(a.get("e_theta_rms_rawref_deg"), 2), "-",
                  f(a.get("track_runs"), None)),
              "| 平滑后参考路径（同子集） | %s | %s | %s | %s | %s |" % (
                  f(a.get("e_y_rms_m"), 4), f(a.get("e_y_max_m"), 4),
                  f(a.get("e_theta_rms_deg"), 2),
                  f(a.get("e_theta_max_deg"), 2),
                  f(a.get("track_runs"), None)),
              "| 差值（平滑器主动偏离成分） | %s | - | %s | - | - |" % (
                  ("%+.4f" % d_rms) if d_rms is not None else "-",
                  ("%+.2f" % d_th) if d_th is not None else "-")]

    lines += ["", "### 平滑后路径口径逐轮明细", "",
              "| 轮次 | 原始路径重建 (m) | 记录值 (m) | 长度偏差 (m) | 逐帧重建偏差 (m) "
              "| 平滑后长度 (m) | 平滑器偏离均值/max (m) | e_y RMS 平滑/原始 (m) "
              "| e_θ RMS 平滑/原始 (°) | 计入 |",
              "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in runs:
        clean = "是" if r.get("in_track_clean") else "否"
        if not r.get("recon_faithful", True):
            clean += " ⚠逐帧不忠实"
        elif not r.get("recon_ok", True):
            clean += " ⚠长度偏离"
        lines.append("| %d | %s | %s | %s | %s | %s | %s / %s | %s / %s | %s / %s | %s |" % (
            r["run"], f(r.get("raw_length_recon_m"), 2),
            f(r.get("raw_length_recorded_m"), 2), f(r.get("raw_length_delta_m"), 2),
            f(r.get("recon_vs_csv_e_y_rms_m"), 3),
            f(r.get("smoothed_length_m"), 2),
            f(r.get("smoother_deviation_mean_m"), 4),
            f(r.get("smoother_deviation_max_m"), 4),
            f(r.get("e_y_rms_m"), 4), f(r.get("e_y_rms_rawref_m"), 4),
            f(r.get("e_theta_rms_deg"), 2),
            f(r.get("e_theta_rms_rawref_deg"), 2),
            clean))

    lines += ["", "说明：", "",
              "1. 平滑器在 `max_deviation=0.08 m` 约束下主动把路径内切/圆滑，"
              "忠实子集内平均偏离原始路径 %s m（最大 %s m）。这是平滑后口径低于"
              "原始栅格口径的直接来源，并非控制器跟踪变差。" % (
                  f(a.get("smoother_deviation_mean_m"), 4),
                  f(a.get("smoother_deviation_max_m"), 4)),
              "2. 同子集对照：横向偏差 RMS 由 %s m（原始栅格）降到 %s m（平滑后），"
              "降幅 %s m，与平滑器平均偏离 %s m 同量级；航向误差 RMS 由 %s° 降到 %s°"
              "（平滑后路径航向连续，直角处不再有航向跳变）。" % (
                  f(a.get("e_y_rms_rawref_m"), 4), f(a.get("e_y_rms_m"), 4),
                  f(d_rms, 4) if d_rms is not None else "-",
                  f(a.get("smoother_deviation_mean_m"), 4),
                  f(a.get("e_theta_rms_rawref_deg"), 2),
                  f(a.get("e_theta_rms_deg"), 2)),
              "3. 逐帧差值（平滑 − 原始）RMS 为 %s m、平均绝对值 %s m；航向差平均"
              "绝对值 %s°。差值不是均匀偏置，而是集中在拐角处（平滑器把直角改成圆弧）。" % (
                  f(a.get("delta_e_y_rms_m"), 4),
                  f(a.get("delta_e_y_absmean_m"), 4),
                  f(a.get("delta_e_theta_absmean_deg"), 2)),
              "4. 重建忠实度：以重建原始路径重算 e_y，与 CSV 记录的（原始参考路径）"
              "e_y 逐帧比较；RMS ≤0.20 m 才计入本补充口径（见上表「逐帧重建偏差」）。"
              "被排除轮次的原因：run1 的原始路径长度差 0.85 m、逐帧差 0.67 m；"
              "run4/run5 记录为北侧绕行（24.3/24.5 m），该绕行来自当时全局代价地图里"
              "由 `/scan` 标记的实时障碍，离线重建（仅静态层）无法复现，"
              "这两轮在主表中同样不计入跟踪误差。",
              "5. 因此本补充口径基于 %d 轮忠实重建结果，结论只针对这些轮次，"
              "不外推到绕行轮次。" % a.get("track_runs", 0),
              ""]
    return lines


def fmt(val, nd):
    if val is None:
        return "-"
    if nd is None:
        return str(val)
    return ("%%.%df" % nd) % val


def main(tags):
    data = {t: load(t) for t in tags}
    aggs = {t: (derive(data[t]) if data[t] else None) for t in tags}
    rows = []
    lines = ["# pathtrack × Nav2 闭环对比汇总", "",
             "场景：acceptance_15x12（静态），起点 (-6.75, -3.00, 1.5708)，"
             "终点 (6.30, 1.20, 1.5708)，每组 5 轮、同一起点扰动序列（seed=42）。",
             "",
             "参考路线口径（三组一致）：每轮传送到位姿收敛后，用 `ComputePathToPose`"
             "（start=当前真值位姿，goal=终点）规划一次固定参考路线，全程以其为基准"
             "逐帧计算横向偏差 `e_y` 与航向误差 `e_theta`；聚合只统计运动帧"
             "（|v|>0.03 m/s），终点原地对齐朝向与恢复性自旋不计入跟踪误差。",
             "基线组无法直接用 `/plan` 话题：默认行为树会把它截断成 0.04–0.15 m。",
             "",
             "跟踪误差聚合再排除失败轮次与「参考路线 > 20 m」的绕行轮次"
             "（规划器个别轮次会选北侧绕行，此时参考路线与控制器实际跟随路径不同源，"
             "e_y 会被放大；三组在相同轮次出现，剔除后对比更干净）；"
             "失败轮次仍计入成功率与耗时。", ""]
    header = "| 指标 | " + " | ".join(
        LABELS.get(t, t) for t in tags) + " |"
    sep = "| --- | " + " | ".join("---" for _ in tags) + " |"
    lines += [header, sep]
    for key, name, nd in FIELDS:
        cells = []
        for t in tags:
            d = aggs[t]
            cells.append("-" if d is None else fmt(d.get(key), nd))
        lines.append("| %s | %s |" % (name, " | ".join(cells)))

    # 相对基线的变化
    base = aggs.get(tags[0]) if tags else None
    if base:
        lines += ["", "## 相对基线变化", ""]
        for key, name, nd in [
                ("e_y_rms_m_mean", "横向偏差 RMS 均值", 4),
                ("e_theta_rms_deg_mean", "航向误差 RMS 均值", 2),
                ("elapsed_sim_s_mean", "平均耗时", 1),
                ("goal_error_m_mean", "终点误差均值", 3)]:
            b = base.get(key)
            if b in (None, 0):
                continue
            cells = []
            for t in tags[1:]:
                d = aggs[t]
                v = None if d is None else d.get(key)
                cells.append("-" if v is None else "%+.1f%%" % (
                    100.0 * (v - b) / b))
            lines.append("| %s | %s |" % (
                name, " | ".join(["(基线)"] + cells)))

    # 补充口径：pp_bspline 以平滑后路径为基准
    sup = load_supplement()
    if sup and "pp_bspline" in tags:
        lines += supplement_lines(sup, aggs.get("pp_bspline"))

    # 逐轮明细
    lines += ["", "## 逐轮明细", ""]
    for t in tags:
        d = data[t]
        if d is None:
            continue
        lines.append("### %s" % LABELS.get(t, t))
        lines.append("")
        lines.append("| 轮次 | 结果 | 耗时 (s) | 参考路线 (m) | 终点误差 (m) | 末朝向差 (°) "
                     "| e_y RMS (m) | e_y max (m) | e_θ RMS (°) "
                     "| 最小静态间距 (m) | AMCL 最大偏差 (m) |")
        lines.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
        for r in d["runs"]:
            amcl = r.get("amcl_err_max_m") or 0.0
            ref_len = r.get("ref_length_m") or 0.0
            flag = ""
            if ref_len > 20.0:
                flag = " ↺绕行"
            if amcl > AMCL_DIVERGE_M:
                flag += " ⚠定位发散"
            lines.append("| %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s%s |" % (
                r["run"], "成功" if r["success"] else str(
                    r.get("reason") or "失败"),
                fmt(r.get("elapsed_sim_s"), 1), fmt(r.get("ref_length_m"), 2),
                fmt(r.get("goal_error_m"), 3),
                fmt(r.get("goal_yaw_err_deg"), 1), fmt(r.get("e_y_rms_m"), 4),
                fmt(r.get("e_y_max_m"), 4), fmt(r.get("e_theta_rms_deg"), 2),
                fmt(r.get("min_static_gap_m"), 3), fmt(amcl, 3), flag))
        smooth = [r for r in d["runs"] if r.get("smoother_updates")]
        if smooth:
            cnt = sum(r["smoother_updates"] for r in smooth)
            devs = [r.get("smoother_deviation_mean_m") for r in smooth
                    if r.get("smoother_deviation_mean_m") is not None]
            lines.append("")
            lines.append("平滑器调用 %d 次，平均偏离 %s m；末端候选样例：`%s`" % (
                cnt, fmt(sum(devs) / len(devs), 4) if devs else "-",
                json.dumps(smooth[-1].get("smoother_last"),
                           ensure_ascii=False)))
        lines.append("")

    out_md = ROOT / "results/summary.md"
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    with open(ROOT / "results/summary.json", "w", encoding="utf-8") as f:
        json.dump({"tags": tags,
                   "aggregate": {t: aggs[t] for t in tags},
                   "pp_bspline_smoothref": sup}, f, indent=1,
                  ensure_ascii=False)
    print("\n".join(lines))
    print("写入", out_md)


if __name__ == "__main__":
    args = sys.argv[1:] or ["baseline", "pp_raw", "pp_bspline"]
    main(args)
