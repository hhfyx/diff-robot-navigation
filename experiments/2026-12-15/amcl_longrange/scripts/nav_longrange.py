#!/usr/bin/env python3
"""长距离动态场景 AMCL 对照采集（教室 / 餐厅，单组 10 轮）。

基于 2026-12-14/batch_scene/nav_test_batch.py（已验证脚本），改动只有三处：
  1. 新增 --config 组标签，写进每轮汇总与逐轮 meta json；
  2. 每轮 initialpose 后显式等待 /amcl_pose（tf map->base_footprint）首帧，
     未到达则重发一次，仍无响应判本轮无效 —— 避免 AMCL 未 active 时写空 CSV；
  3. 逐轮写 <csv>_runK.json 记录起点/终点/配置，便于事后复核。

判定：navigation 动作返回 SUCCEEDED 只记 nav_success；真值终点误差 ≤0.25 m 且
末朝向差 ≤15° 才记 truth_success；nav_success 而 truth_success=false 记 false_success。
"""
import argparse
import csv
import json
import math
import os
import random
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class NavTest(Node):
    def __init__(self, model, timeout, config, truth_xy_tol=0.25,
                 truth_yaw_tol=15.0, events_topic=""):
        super().__init__("nav_amcl_longrange")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=True)])
        self.model = model
        self.timeout = timeout
        self.config = config
        self.truth_xy_tol = truth_xy_tol
        self.truth_yaw_tol = truth_yaw_tol
        self.truth = None
        self.rows = []
        self.events = []
        self.amcl_seen = False
        self.t0 = None

        self.tf = Buffer()
        TransformListener(self.tf, self)

        self.create_subscription(ModelStates, "/model_states",
                                 self.on_models, 10)
        if events_topic:
            self.create_subscription(String, events_topic,
                                     lambda m: self.events.append(m.data), 20)
        self.initpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self.cli = None
        for name in ("/gazebo/set_entity_state", "/set_entity_state"):
            c = self.create_client(SetEntityState, name)
            if c.wait_for_service(timeout_sec=5.0):
                self.cli = c
                self.get_logger().info("使用服务 %s" % name)
                break
        if self.cli is None:
            raise RuntimeError("找不到 set_entity_state 服务")
        self.action = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.cmd = (0.0, 0.0)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_timer(0.1, self.log_pose)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def on_models(self, msg):
        if self.model in msg.name:
            p = msg.pose[msg.name.index(self.model)]
            self.truth = (p.position.x, p.position.y, p.orientation.w,
                          p.orientation.x, p.orientation.y, p.orientation.z)

    def truth_xy_yaw(self):
        if self.truth is None:
            return None
        x, y, qw, qx, qy, qz = self.truth
        yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                         1.0 - 2.0 * (qy * qy + qz * qz))
        return x, y, yaw

    def amcl_xy_yaw(self):
        try:
            tr = self.tf.lookup_transform(
                "map", "base_footprint", rclpy.time.Time(),
                timeout=Duration(seconds=0.02))
            tt = tr.transform.translation
            q = tr.transform.rotation
            ayaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return tt.x, tt.y, ayaw
        except Exception:
            return None

    def log_pose(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        xy_yaw = self.truth_xy_yaw()
        amcl = self.amcl_xy_yaw()
        if amcl is not None:
            self.amcl_seen = True
        if xy_yaw is not None:
            self.rows.append((t,) + xy_yaw +
                             (amcl if amcl else (None, None, None)) + (self.cmd,))

    # ---------- 传送 / 初始位姿 ----------
    def teleport(self, x, y, yaw):
        req = SetEntityState.Request()
        req.state.name = self.model
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quat(yaw)
        req.state.pose.orientation.x = qx
        req.state.pose.orientation.y = qy
        req.state.pose.orientation.z = qz
        req.state.pose.orientation.w = qw
        req.state.twist.linear.x = 0.0
        req.state.twist.linear.y = 0.0
        req.state.twist.linear.z = 0.0
        req.state.twist.angular.x = 0.0
        req.state.twist.angular.y = 0.0
        req.state.twist.angular.z = 0.0
        if not self.cli.service_is_ready():
            self.cli.wait_for_service(timeout_sec=20.0)
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        if fut.result() is None or not fut.result().success:
            raise RuntimeError("传送失败: %s" % (fut.result(),))
        self.get_logger().info("已传送到 (%.3f, %.3f, yaw=%.3f)" % (x, y, yaw))

    def send_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = float(x)
        m.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        m.pose.pose.orientation.z = qz
        m.pose.pose.orientation.w = qw
        self.initpose_pub.publish(m)
        self.get_logger().info("已发布 AMCL 初始位姿 (%.3f, %.3f)" % (x, y))

    def wait_amcl(self, timeout_s=8.0):
        """/amcl_pose 首帧保护：AMCL 未 active 时不写空 CSV。"""
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.amcl_seen:
                return True
        return False

    # ---------- 导航 ----------
    def navigate(self, goal):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(goal[0])
        g.pose.pose.position.y = float(goal[1])
        qx, qy, qz, qw = yaw_to_quat(goal[2])
        g.pose.pose.orientation.z = qz
        g.pose.pose.orientation.w = qw

        # 动作服务器发现给足 90 s：CLI/守护进程缓存偶尔会误判，直接走 DDS 等待
        if not self.action.server_is_ready():
            t_end = time.monotonic() + 90.0
            while time.monotonic() < t_end:
                rclpy.spin_once(self, timeout_sec=0.2)
                if self.action.server_is_ready():
                    break
            else:
                return {"success": False, "reason": "action server 不可用"}
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        fut = self.action.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            return {"success": False, "reason": "goal rejected"}

        deadline = self.get_clock().now() + Duration(seconds=self.timeout)
        deadline_wall = time.monotonic() + self.timeout * 1.5 + 30.0
        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.get_clock().now() >= deadline or \
                    time.monotonic() >= deadline_wall:
                # 取消必须用 async + spin，同步 cancel 会卡死（2026-12-14 实测）
                cf = gh.cancel_goal_async()
                t_end = time.monotonic() + 8.0
                while not cf.done() and time.monotonic() < t_end:
                    rclpy.spin_once(self, timeout_sec=0.1)
                t_end = time.monotonic() + 5.0
                while not res_fut.done() and time.monotonic() < t_end:
                    rclpy.spin_once(self, timeout_sec=0.1)
                return {"success": False,
                        "reason": "timeout %ds" % self.timeout}
        res = res_fut.result()
        return {"success": res.status == 4, "status_code": res.status}

    def save_run(self, csv_path, start, goal, nav_res):
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "yaw",
                        "amcl_x", "amcl_y", "amcl_yaw", "v_cmd", "w_cmd"])
            for r in self.rows:
                line = ["%.3f" % r[0]] + ["%.4f" % v for v in r[1:4]]
                line += (["%.4f" % v for v in r[4:7]]
                         if r[4] is not None else ["", "", ""])
                v, w_ = r[7]
                line += ["%.4f" % v, "%.4f" % w_]
                w.writerow(line)
        s = dict(nav_res)
        s.setdefault("status_code", -1)
        s["config"] = self.config
        s["start"] = list(start)
        s["goal"] = list(goal)
        if self.rows:
            path = 0.0
            prev = (self.rows[0][1], self.rows[0][2])
            for r in self.rows[1:]:
                path += math.hypot(r[1] - prev[0], r[2] - prev[1])
                prev = (r[1], r[2])
            xy1 = (self.rows[-1][1], self.rows[-1][2])
            s["truth_final"] = [round(xy1[0], 3), round(xy1[1], 3)]
            s["truth_path_m"] = round(path, 2)
            s["goal_error_m"] = round(
                math.hypot(xy1[0] - goal[0], xy1[1] - goal[1]), 3)
            yaw_err = abs(math.atan2(
                math.sin(self.rows[-1][3] - goal[2]),
                math.cos(self.rows[-1][3] - goal[2])))
            s["goal_yaw_err_deg"] = round(math.degrees(yaw_err), 1)
            amcl_rows = [r for r in self.rows if r[4] is not None]
            s["amcl_samples"] = len(amcl_rows)
            if amcl_rows:
                errs = [math.hypot(r[1] - r[4], r[2] - r[5]) for r in amcl_rows]
                s["amcl_err_max_m"] = round(max(errs), 3)
                s["amcl_err_final_m"] = round(
                    math.hypot(amcl_rows[-1][1] - amcl_rows[-1][4],
                               amcl_rows[-1][2] - amcl_rows[-1][5]), 3)
            if self.t0 is not None:
                s["elapsed_sim_s"] = round(self.rows[-1][0] - self.t0, 1)
        # 真值成功判定（导航器状态码只作参考）
        err = s.get("goal_error_m")
        yerr = s.get("goal_yaw_err_deg")
        nav_ok = bool(s.get("success"))
        truth_ok = (err is not None and err <= self.truth_xy_tol and
                    yerr is not None and yerr <= self.truth_yaw_tol)
        s["nav_success"] = nav_ok
        s["truth_success"] = bool(truth_ok)
        s["false_success"] = bool(nav_ok and not truth_ok)
        s["truth_reached_0.15m"] = bool(err is not None and err <= 0.15)
        return s


def append_progress(path, label, idx, total, s):
    ts = time.strftime("%Y-%m-%d %H:%M:%S")
    if s.get("truth_success"):
        result = "真值成功"
    elif s.get("false_success"):
        result = "假成功"
    elif "timeout" in str(s.get("reason", "")).lower():
        result = "超时"
    else:
        result = "失败"
    err = s.get("goal_error_m")
    note = "导航器状态 %s" % s.get("status_code", "-")
    note += "，用时 %s s" % s.get("elapsed_sim_s", "-")
    if s.get("goal_yaw_err_deg") is not None:
        note += "，末朝向差 %.1f°" % s["goal_yaw_err_deg"]
    if s.get("amcl_err_max_m") is not None:
        note += "，AMCL 最大偏差 %.3f m" % s["amcl_err_max_m"]
    with open(path, "a", encoding="utf-8") as f:
        f.write("%s | %s | 轮次 %d/%d | %s | %s | %s\n" % (
            ts, label, idx, total, result,
            ("%.3f m" % err) if err is not None else "-", note))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="diff_chassis")
    ap.add_argument("--config", required=True, help="组标签：default / beam_tuned")
    ap.add_argument("--start", nargs=3, type=float, required=True,
                    metavar=("X", "Y", "YAW"))
    ap.add_argument("--goal", nargs=3, type=float, required=True,
                    metavar=("X", "Y", "YAW"))
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--perturb", type=float, default=0.05,
                    help="起点位置扰动半径 m；朝向扰动固定 0.1 rad")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--first", type=int, default=1,
                    help="从第几轮开始跑（断点续做；起点扰动序列与整组一致）")
    ap.add_argument("--csv", required=True, help="CSV 前缀（含目录）")
    ap.add_argument("--out", required=True, help="汇总 JSON 输出路径")
    ap.add_argument("--timeout", type=float, default=240.0)
    ap.add_argument("--progress", default="")
    ap.add_argument("--label", default="")
    ap.add_argument("--events-topic", default="")
    ap.add_argument("--truth-xy-tol", type=float, default=0.25)
    ap.add_argument("--truth-yaw-tol", type=float, default=15.0)
    a = ap.parse_args()

    rng = random.Random(a.seed)
    rclpy.init()
    node = NavTest(a.model, a.timeout, a.config,
                   a.truth_xy_tol, a.truth_yaw_tol, a.events_topic)

    t_wait = time.time()
    while node.truth is None and time.time() - t_wait < 30.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.truth is None:
        raise SystemExit("30 s 内未收到 /model_states 真值")
    time.sleep(1.0)

    summaries = []
    infra_fail = 0
    for i in range(1, a.runs + 1):
        dx = rng.uniform(-a.perturb, a.perturb)
        dy = rng.uniform(-a.perturb, a.perturb)
        dyaw = rng.uniform(-0.1, 0.1)
        start = (a.start[0] + dx, a.start[1] + dy, a.start[2] + dyaw)
        if i < a.first:
            continue          # 断点续做：跳过已完成轮次，但保留同一扰动序列
        node.rows = []
        node.events = []
        node.amcl_seen = False
        node.teleport(*start)
        node.send_initial_pose(start[0], start[1], start[2])
        if not node.wait_amcl(8.0):
            node.send_initial_pose(start[0], start[1], start[2])
            if not node.wait_amcl(8.0):
                raise SystemExit("第 %d 轮 initialpose 未被接受"
                                 "（AMCL 未发布 map->base_footprint）" % i)
        # 用自旋等待（而非 time.sleep）让 TF 缓冲跟上 AMCL 的收敛，
        # 否则清空 rows 后第一帧仍可能读到初始 (0,0) 的旧变换
        t_end = time.monotonic() + 3.0
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.rows = []
        node.events = []
        nav_res = node.navigate(a.goal)
        rclpy.spin_once(node, timeout_sec=0.5)
        s = node.save_run("%s%d.csv" % (a.csv, i), start, a.goal, nav_res)
        s["run"] = i
        s["seed"] = a.seed
        s["latch_triggers"] = sum(1 for e in node.events
                                  if e.startswith("LATCH_START"))
        s["backup_triggers"] = sum(1 for e in node.events
                                   if e.startswith("LATCH_BACKUP"))
        with open("%s%d.json" % (a.csv, i), "w") as f:
            json.dump({"config": a.config, "run": i, "seed": a.seed,
                       "start": list(start), "goal": list(a.goal)}, f)
        summaries.append(s)
        print("run %d/%d: %s" % (i, a.runs, json.dumps(s, ensure_ascii=False)),
              flush=True)
        if a.progress:
            append_progress(a.progress, a.label or a.config, i, a.runs, s)
        # 底座/导航栈中途被杀时，后续轮次会连续出现"goal rejected"，
        # 继续跑只会产生无效轮次：连续 2 次即中止本组
        if "goal rejected" in str(s.get("reason", "")) or \
                "action server" in str(s.get("reason", "")):
            infra_fail += 1
            if infra_fail >= 2:
                print("ERROR: 导航栈疑似已死亡（连续 %d 轮目标被拒），中止本组"
                      % infra_fail, flush=True)
                break
        else:
            infra_fail = 0

    # 断点续做：与已有汇总按轮次合并，聚合统计基于合并后的全集
    prev = {}
    if os.path.exists(a.out):
        try:
            with open(a.out) as f:
                prev = {r["run"]: r for r in json.load(f).get("runs", [])}
        except Exception as e:
            print("WARN: 已有汇总无法解析，按空处理: %s" % e, flush=True)
    for s in summaries:
        prev[s["run"]] = s
    all_sums = [prev[k] for k in sorted(prev)]
    n = len(all_sums)
    ok = [s for s in all_sums if s.get("truth_success")]
    nav_ok = [s for s in all_sums if s.get("nav_success")]
    agg = {
        "config": a.config,
        "runs": n,
        "truth_success": len(ok),
        "success_rate": round(len(ok) / n, 3),
        "nav_success": len(nav_ok),
        "false_success": sum(1 for s in all_sums if s.get("false_success")),
        "elapsed_sim_s_mean": round(sum(
            s.get("elapsed_sim_s", 0.0) for s in all_sums) / n, 1),
        "goal_error_m_mean": round(sum(
            s.get("goal_error_m", 0.0) for s in all_sums) / n, 3),
        "goal_error_m_max": max(
            (s.get("goal_error_m", 0.0) for s in all_sums), default=None),
        "goal_yaw_err_deg_mean": round(sum(
            s.get("goal_yaw_err_deg", 0.0) for s in all_sums) / n, 1),
        "amcl_err_max_m_max": max(
            (s.get("amcl_err_max_m", 0.0) for s in all_sums), default=None),
    }
    out = {"aggregate": agg, "runs": all_sums}
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print("AGGREGATE", json.dumps(agg, ensure_ascii=False), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
