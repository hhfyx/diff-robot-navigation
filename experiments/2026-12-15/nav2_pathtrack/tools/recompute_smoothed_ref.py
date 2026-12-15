#!/usr/bin/env python3
"""以 B 样条平滑后路径为基准，重算 pp_bspline 组的横向/航向误差（补充口径）。

背景（口径澄清）：
  * 原始实验里 `/plan` 由 planner_server 发布，承载的是**规划器原始栅格路径**；
    平滑后路径经行为树黑板进入 `FollowPath`，控制器再转发到
    `/pathtrack/active_path`。两者都没有逐帧落盘。
  * 因此本脚本用与实验**完全相同**的 planner（NavFn A*）与
    `bspline_smoother`（blocked_cost=170 等）离线重建每轮的
    原始参考路径 → 平滑后参考路径，再以平滑后路径为基准，
    对原始 CSV 中记录的**同一批逐帧真值位姿**重算 e_y / e_theta。
  * 重建的原始路径长度会与 raw JSON 里记录的 `ref_length_m` 比对，
    偏差写进结果，作为重建是否忠实的校验。

约束：
  * 不修改 data/pp_bspline/*.csv 与 results/raw/pp_bspline.json；
  * 结果单独写 results/raw/pp_bspline_smoothref.json，
    每轮原始/平滑路径点写 results/paths/。

用法（需先 source ROS 与叠加层，并已启动 recon_smoothref.launch.py）:
    python3 tools/recompute_smoothed_ref.py
"""
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, SmoothPath
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ROOT = Path(__file__).resolve().parent.parent
TAG = "pp_bspline"
GOAL = (6.30, 1.20, 1.5708)
MOVING_V = 0.03
AMCL_DIVERGE_M = 20.0


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def resample(xy, step=0.01):
    xy = np.asarray(xy, dtype=float)
    seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    s = np.concatenate(([0.0], np.cumsum(seg)))
    if s[-1] < 1e-9:
        return xy[:2].copy(), np.zeros(2)
    n = max(2, int(math.ceil(s[-1] / step)) + 1)
    t = np.linspace(0.0, s[-1], n)
    x = np.interp(t, s, xy[:, 0])
    y = np.interp(t, s, xy[:, 1])
    x[0], y[0] = xy[0]
    x[-1], y[-1] = xy[-1]
    d = np.hypot(np.diff(x), np.diff(y))
    s2 = np.concatenate(([0.0], np.cumsum(d)))
    return np.column_stack((x, y)), s2


def path_geometry(xy):
    dense, s = resample(xy, 0.01)
    n = len(dense)
    heading = np.zeros(n)
    if n >= 2:
        d = np.empty_like(dense)
        d[1:-1] = dense[2:] - dense[:-2]
        d[0] = dense[1] - dense[0]
        d[-1] = dense[-1] - dense[-2]
        heading = np.arctan2(d[:, 1], d[:, 0])
    return dense, s, heading


def path_msg_xy(path_msg):
    return np.array([[p.pose.position.x, p.pose.position.y]
                     for p in path_msg.poses], dtype=float)


def read_csv(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            def num(k):
                v = r.get(k, "")
                return float(v) if v not in ("", None) else None
            rows.append(dict(t=num("t"), x=num("x"), y=num("y"), yaw=num("yaw"),
                             v=num("v_cmd"), e_y=num("e_y"),
                             e_th_deg=num("e_theta_deg"),
                             ref_s=num("ref_s")))
    return rows


class Recon(Node):
    def __init__(self):
        super().__init__("recon_smoothref")
        self.planner = ActionClient(self, ComputePathToPose,
                                    "compute_path_to_pose")
        self.smoother = ActionClient(self, SmoothPath, "smooth_path")
        self._map_received = False
        # 静态层要先收到 /map（transient local）才能建出正确栅格，
        # 否则第一轮会规划成穿过墙体的直线
        self.create_subscription(
            OccupancyGrid, "/map", self._on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))

    def _on_map(self, msg):
        self._map_received = True

    def wait_map(self, timeout=30.0):
        t0 = time.monotonic()
        while not self._map_received and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.2)
        if not self._map_received:
            raise RuntimeError("未收到 /map，静态层无法建立")
        time.sleep(2.0)   # 留出 static_layer / inflation_layer 更新时间

    def _pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def plan(self, start_xy_yaw, timeout=30.0):
        if not self.planner.wait_for_server(timeout_sec=timeout):
            raise RuntimeError("compute_path_to_pose 不可用")
        g = ComputePathToPose.Goal()
        g.start = self._pose(*start_xy_yaw)
        g.goal = self._pose(*GOAL)
        g.use_start = True   # 否则 planner 会用当前机器人位姿（本离线环境为原点）
        gh = self._send_with_retry(self.planner, g, timeout, "planner")
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        res = rf.result()
        if res is None:
            raise RuntimeError("planner 结果超时")
        if len(res.result.path.poses) < 2:
            raise RuntimeError("planner 返回空路径 status=%s" % res.status)
        return res.result.path

    def smooth(self, path_msg, timeout=30.0):
        if not self.smoother.wait_for_server(timeout_sec=timeout):
            raise RuntimeError("smooth_path 不可用")
        g = SmoothPath.Goal()
        g.path = path_msg
        g.smoother_id = "bspline_smoother"
        g.max_smoothing_duration.sec = 2
        g.check_for_collisions = True   # 与自定义行为树 SmoothPath 节点一致
        gh = self._send_with_retry(self.smoother, g, timeout, "smoother")
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        res = rf.result()
        if res is None:
            raise RuntimeError("smoother 结果超时")
        if not res.result.was_completed or \
                len(res.result.path.poses) < 2:
            raise RuntimeError("smoother 未完成 was_completed=%s status=%s" % (
                res.result.was_completed, res.status))
        return res.result.path

    def _send_with_retry(self, client, goal, timeout, kind):
        """生命周期节点配置完就创建了 action server，但未激活时会拒收 goal；
        这里重试直到激活完成（最多约 40 s）。"""
        for attempt in range(20):
            fut = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
            gh = fut.result()
            if gh is not None and gh.accepted:
                return gh
            print("[%s] goal 未接受（第 %d 次），等生命周期激活..." % (
                kind, attempt + 1), flush=True)
            time.sleep(2.0)
        raise RuntimeError("%s goal 多次未被接受（生命周期未激活？）" % kind)


def track_errors(rows, geom):
    """以 geom 为基准，对逐帧真值位姿算 e_y / e_theta（只保留运动帧）。"""
    dense, s, heading = geom
    ey, eth, raw_ey, raw_eth, d_ey, d_eth = [], [], [], [], [], []
    n_moving = 0
    for r in rows:
        if r["x"] is None or abs(r["v"] or 0.0) <= MOVING_V:
            continue
        if r["e_y"] is None:
            continue
        d = np.hypot(dense[:, 0] - r["x"], dense[:, 1] - r["y"])
        k = int(np.argmin(d))
        h = float(heading[k])
        e_y = -math.sin(h) * (r["x"] - dense[k, 0]) + \
            math.cos(h) * (r["y"] - dense[k, 1])
        e_th = wrap(r["yaw"] - h)
        ey.append(e_y)
        eth.append(e_th)
        raw_ey.append(r["e_y"])
        raw_eth.append(math.radians(r["e_th_deg"]))
        d_ey.append(e_y - r["e_y"])
        d_eth.append(math.degrees(wrap(e_th - math.radians(r["e_th_deg"]))))
        n_moving += 1
    if not n_moving:
        return None
    ey = np.array(ey)
    eth = np.array(eth)
    d_ey = np.array(d_ey)
    d_eth = np.array(d_eth)
    return {
        "moving_samples": n_moving,
        "e_y_rms_m": round(float(np.sqrt(np.mean(ey ** 2))), 4),
        "e_y_max_m": round(float(np.max(np.abs(ey))), 4),
        "e_theta_rms_deg": round(float(np.degrees(
            np.sqrt(np.mean(eth ** 2)))), 2),
        "e_theta_max_deg": round(float(np.degrees(
            np.max(np.abs(eth)))), 2),
        "e_y_rms_rawref_m": round(float(np.sqrt(
            np.mean(np.array(raw_ey) ** 2))), 4),
        "e_theta_rms_rawref_deg": round(float(np.degrees(np.sqrt(
            np.mean(np.array(raw_eth) ** 2)))), 2),
        "delta_e_y_rms_m": round(float(np.sqrt(np.mean(d_ey ** 2))), 4),
        "delta_e_y_mean_m": round(float(np.mean(d_ey)), 4),
        "delta_e_y_absmean_m": round(float(np.mean(np.abs(d_ey))), 4),
        "delta_e_theta_rms_deg": round(float(np.sqrt(
            np.mean(np.radians(d_eth) ** 2)) * 180.0 / math.pi), 2),
        "delta_e_theta_absmean_deg": round(float(np.mean(np.abs(d_eth))), 2),
    }


def recon_validation(rows, raw_geom):
    """忠实度校验：用重建的原始路径重算 e_y，与 CSV 记录的（原始参考路径）e_y 比。"""
    dense, s, heading = raw_geom
    diffs = []
    for r in rows:
        if r["x"] is None or abs(r["v"] or 0.0) <= MOVING_V:
            continue
        if r["e_y"] is None:
            continue
        d = np.hypot(dense[:, 0] - r["x"], dense[:, 1] - r["y"])
        k = int(np.argmin(d))
        h = float(heading[k])
        e_y = -math.sin(h) * (r["x"] - dense[k, 0]) + \
            math.cos(h) * (r["y"] - dense[k, 1])
        diffs.append(e_y - r["e_y"])
    if not diffs:
        return {}
    a = np.array(diffs)
    return {"recon_vs_csv_e_y_rms_m": round(float(np.sqrt(np.mean(a ** 2))), 4),
            "recon_vs_csv_e_y_absmean_m": round(float(np.mean(np.abs(a))), 4)}


def smoother_deviation(raw_geom, smooth_geom):
    """平滑器主动偏离：原始路径各点（1 cm）到平滑后路径的最短距离。"""
    raw, _, _ = raw_geom
    sm, _, _ = smooth_geom
    d = np.sqrt(((raw[:, None, :] - sm[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
    return round(float(np.mean(d)), 4), round(float(np.max(d)), 4)


def main():
    out_json = ROOT / ("results/raw/%s_smoothref.json" % TAG)
    raw_json = json.loads((ROOT / ("results/raw/%s.json" % TAG)).read_text(
        encoding="utf-8"))
    runs_meta = {r["run"]: r for r in raw_json["runs"]}
    paths_dir = ROOT / "results/paths"
    paths_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = Recon()
    records = []
    try:
        node.wait_map(30.0)
        for idx in sorted(runs_meta):
            meta = runs_meta[idx]
            rows = read_csv(ROOT / ("data/%s/run_run%d.csv" % (TAG, idx)))
            first = next(r for r in rows if r["x"] is not None)
            start = (first["x"], first["y"], first["yaw"])

            raw_path = node.plan(start)
            raw_xy = path_msg_xy(raw_path)
            raw_geom = path_geometry(raw_xy)
            raw_len = float(raw_geom[1][-1])

            smooth_path = node.smooth(raw_path)
            sm_xy = path_msg_xy(smooth_path)
            sm_geom = path_geometry(sm_xy)
            sm_len = float(sm_geom[1][-1])

            # 落盘路径点，便于复核
            for name, xy in (("raw", raw_xy), ("smooth", sm_xy)):
                p = paths_dir / ("%s_run%d_%s.csv" % (TAG, idx, name))
                with open(p, "w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["x", "y"])
                    for x, y in xy:
                        w.writerow(["%.4f" % x, "%.4f" % y])

            m = track_errors(rows, sm_geom)
            dev_mean, dev_max = smoother_deviation(raw_geom, sm_geom)
            val = recon_validation(rows, raw_geom)
            rec = {
                "run": idx,
                "start": [round(v, 4) for v in start],
                "raw_length_recon_m": round(raw_len, 3),
                "raw_length_recorded_m": meta.get("ref_length_m"),
                "raw_length_delta_m": round(
                    raw_len - (meta.get("ref_length_m") or raw_len), 3),
                "smoothed_length_m": round(sm_len, 3),
                "smoother_deviation_mean_m": dev_mean,
                "smoother_deviation_max_m": dev_max,
                "success": meta.get("success"),
                "amcl_err_max_m": meta.get("amcl_err_max_m"),
                "recon_ok": bool(abs(raw_len - (
                    meta.get("ref_length_m") or raw_len))
                    <= max(0.8, 0.05 * (meta.get("ref_length_m") or raw_len))),
                "recon_faithful": bool(
                    val.get("recon_vs_csv_e_y_rms_m", 9.9) <= 0.20),
                "in_track_clean": bool(
                    meta.get("success")
                    and 15.0 <= (meta.get("ref_length_m") or 0.0) <= 20.0
                    and (meta.get("amcl_err_max_m") or 0.0) <= AMCL_DIVERGE_M
                    and abs(raw_len - (
                        meta.get("ref_length_m") or raw_len))
                    <= max(0.8, 0.05 * (meta.get("ref_length_m") or raw_len))
                    and val.get("recon_vs_csv_e_y_rms_m", 9.9) <= 0.20),
            }
            rec.update(m or {})
            rec.update(val)
            records.append(rec)
            print("run %d: raw_recon=%.2f recorded=%s smooth=%.2f "
                  "e_y_smooth=%.4f e_y_raw=%.4f e_th_smooth=%.2f "
                  "recon_vs_csv=%.3f" % (
                      idx, raw_len, meta.get("ref_length_m"), sm_len,
                      rec.get("e_y_rms_m", -1),
                      rec.get("e_y_rms_rawref_m", -1),
                      rec.get("e_theta_rms_deg", -1),
                      rec.get("recon_vs_csv_e_y_rms_m", -1)), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    clean = [r for r in records if r["in_track_clean"]]

    def mean(key):
        vals = [r[key] for r in clean if r.get(key) is not None]
        return round(sum(vals) / len(vals), 4) if vals else None

    def mx(key):
        vals = [r[key] for r in clean if r.get(key) is not None]
        return round(max(vals), 4) if vals else None

    agg = {
        "track_runs": len(clean),
        "e_y_rms_m": mean("e_y_rms_m"),
        "e_y_max_m": mx("e_y_max_m"),
        "e_theta_rms_deg": mean("e_theta_rms_deg"),
        "e_theta_max_deg": mx("e_theta_max_deg"),
        "e_y_rms_rawref_m": mean("e_y_rms_rawref_m"),
        "e_theta_rms_rawref_deg": mean("e_theta_rms_rawref_deg"),
        "delta_e_y_rms_m": mean("delta_e_y_rms_m"),
        "delta_e_y_absmean_m": mean("delta_e_y_absmean_m"),
        "delta_e_theta_absmean_deg": mean("delta_e_theta_absmean_deg"),
        "smoother_deviation_mean_m": mean("smoother_deviation_mean_m"),
        "smoother_deviation_max_m": mx("smoother_deviation_max_m"),
        "recon_vs_csv_e_y_rms_m": mean("recon_vs_csv_e_y_rms_m"),
        "recon_vs_csv_e_y_absmean_m": mean("recon_vs_csv_e_y_absmean_m"),
        "raw_length_delta_absmax_m": max(
            (abs(r["raw_length_delta_m"]) for r in records), default=None),
    }
    out = {
        "note": "以平滑后路径为基准的补充口径；原始路径由同一 planner/smoother "
                "从每轮首帧真值位姿离线重建，并用 raw JSON 的 ref_length_m 校验",
        "baseline_metric_source": "data/pp_bspline/run_runN.csv 中的 e_y/e_theta "
                                  "（以固定原始栅格参考路径为基准）",
        "aggregate": agg,
        "runs": records,
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print("AGGREGATE", json.dumps(agg, ensure_ascii=False), flush=True)
    print("写入", out_json, flush=True)


if __name__ == "__main__":
    main()
