#!/usr/bin/env python3
"""pathtrack 闭环验证采集脚本（2026-12-15）。

相对 2026-12-14/work/nav_test.py 的改动：
  - 订阅控制器实际跟踪的参考路径（RPP 基线用 /plan，纯跟踪组用控制器发布的
    /pathtrack/active_path），逐帧计算横向偏差 e_y 与航向误差 e_theta；
  - 只保留静态场景所需的统计（真值位姿、AMCL 误差、静态最小间距、速度/加速度）；
  - 不再包含动态行人/家具与闩锁事件统计。

用法:
    python3 nav_test_pt.py --start -6.75 -3.00 1.5708 --goal 6.30 1.20 1.5708 \
        --runs 5 --csv data/pp_bspline/run --out results/raw/pp_bspline.json \
        --ref-topic /pathtrack/active_path --timeout 240
"""
import argparse
import csv
import json
import math
import random
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Path
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


HALF = 0.22          # 车体半宽（0.44 × 0.44）

# acceptance_15x12.world 的静态几何
STATIC_AABB = [
    (-7.56, -6.06, 7.56, -5.94),    # south wall
    (-7.56, 5.94, 7.56, 6.06),      # north wall
    (-7.56, -6.06, -7.44, 6.06),    # west wall
    (7.44, -6.06, 7.56, 6.06),      # east wall
    (0.94, -6.00, 1.06, -0.50),     # p1_lower
    (0.94, 0.50, 1.06, 2.00),       # p1_upper
    (1.00, 1.94, 5.50, 2.06),       # p2_left
    (6.50, 1.94, 7.50, 2.06),       # p2_right
    (-6.06, -4.60, -5.94, 4.60),    # corridor_east_wall
    (2.90, 4.30, 3.50, 4.90),       # box_a
    (2.80, -3.40, 3.20, -1.00),     # box_b
    (-3.75, 1.25, -3.25, 1.75),     # box_c
]
STATIC_CYL = [(5.0, -4.4, 0.25), (-4.6, -2.0, 0.20)]


def _seg_dist(p1, p2, p3, p4):
    def pt_seg(p, a, b):
        abx, aby = b[0] - a[0], b[1] - a[1]
        apx, apy = p[0] - a[0], p[1] - a[1]
        L2 = abx * abx + aby * aby
        if L2 <= 1e-12:
            return math.hypot(apx, apy)
        t = max(0.0, min(1.0, (apx * abx + apy * aby) / L2))
        return math.hypot(apx - t * abx, apy - t * aby)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    d1, d2 = cross(p3, p4, p1), cross(p3, p4, p2)
    d3, d4 = cross(p1, p2, p3), cross(p1, p2, p4)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
        return 0.0
    return min(pt_seg(p1, p3, p4), pt_seg(p2, p3, p4),
               pt_seg(p3, p1, p2), pt_seg(p4, p1, p2))


def _rect_corners(cx, cy, hx, hy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        out.append((cx + sx * hx * c - sy * hy * s,
                    cy + sx * hx * s + sy * hy * c))
    return out


def rect_rect_gap(rel, half_a, hb, obs_yaw_rel):
    cy, sy = math.cos(obs_yaw_rel), math.sin(obs_yaw_rel)
    ax = (cy, sy)
    ay = (-sy, cy)
    pen = None
    ok = True
    for axis in ((1.0, 0.0), (0.0, 1.0), ax, ay):
        ra = half_a * (abs(axis[0]) + abs(axis[1]))
        rb = hb[0] * abs(axis[0] * ax[0] + axis[1] * ax[1]) + \
            hb[1] * abs(axis[0] * ay[0] + axis[1] * ay[1])
        sep = abs(rel[0] * axis[0] + rel[1] * axis[1]) - (ra + rb)
        if sep > 0:
            ok = False
        pen = sep if pen is None else max(pen, sep)
    if ok:
        return pen if pen is not None else 0.0
    A = _rect_corners(0.0, 0.0, half_a, half_a, 0.0)
    B = _rect_corners(rel[0], rel[1], hb[0], hb[1], obs_yaw_rel)
    best = 1e9
    for i in range(4):
        for j in range(4):
            best = min(best, _seg_dist(A[i], A[(i + 1) % 4],
                                       B[j], B[(j + 1) % 4]))
    return best


def circle_gap(rel, r):
    px = max(-HALF, min(HALF, rel[0]))
    py = max(-HALF, min(HALF, rel[1]))
    return math.hypot(rel[0] - px, rel[1] - py) - r


def static_gap(x, y, yaw):
    c, s = math.cos(-yaw), math.sin(-yaw)
    best = 1e9
    for x0, y0, x1, y1 in STATIC_AABB:
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        ex, ey = cx - x, cy - y
        rel = (c * ex - s * ey, s * ex + c * ey)
        best = min(best, rect_rect_gap(
            rel, HALF, ((x1 - x0) / 2.0, (y1 - y0) / 2.0), -yaw))
    for cx, cy, r in STATIC_CYL:
        ex, ey = cx - x, cy - y
        rel = (c * ex - s * ey, s * ex + c * ey)
        best = min(best, circle_gap(rel, r))
    return best


def resample(xy, step):
    seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    s = np.concatenate(([0.0], np.cumsum(seg)))
    if s[-1] < 1e-9:
        return xy[:2], np.zeros(2)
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
    dense, s = resample(np.asarray(xy, dtype=float), 0.01)
    n = len(dense)
    heading = np.zeros(n)
    if n >= 2:
        d = np.empty_like(dense)
        d[1:-1] = dense[2:] - dense[:-2]
        d[0] = dense[1] - dense[0]
        d[-1] = dense[-1] - dense[-2]
        heading = np.arctan2(d[:, 1], d[:, 0])
    kappa = np.zeros(n)
    if n >= 3:
        a, b, c = dense[:-2], dense[1:-1], dense[2:]
        ab = np.hypot(*(b - a).T)
        bc = np.hypot(*(c - b).T)
        ca = np.hypot(*(a - c).T)
        cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - \
                (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
        denom = ab * bc * ca
        safe = denom > 1e-12
        kk = np.zeros_like(denom)
        kk[safe] = 2.0 * cross[safe] / denom[safe]
        kappa[1:-1] = kk
        kappa[0], kappa[-1] = kk[0], kk[-1]
    return dense, s, heading, kappa


class NavTest(Node):
    def __init__(self, model, timeout, ref_topic, status_topic="",
                 use_planner_action=False, goal_pose=None, fixed_ref=False):
        super().__init__("nav_pathtrack_test")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=True)])
        self.model = model
        self.timeout = timeout
        self.truth = None
        self.rows = []
        self.ref = None
        self.ref_updates = 0
        self.smoother_msgs = []
        self.status_topic = status_topic
        self.min_static_gap = float("inf")
        self.max_speed = 0.0
        self.max_accel = 0.0
        self._prev_v = None
        self._prev_v_t = None
        self.cmd = (0.0, 0.0)
        self.t0 = None
        self._last_planner_call = 0.0
        # planner action 模式标志必须在创建订阅前赋值（on_ref 依赖它）
        self.use_planner_action = use_planner_action
        self.fixed_ref = fixed_ref
        self.goal_pose = goal_pose
        self._planner_client = None
        self._planner_inflight = False

        self.tf = Buffer()
        TransformListener(self.tf, self)

        self.create_subscription(ModelStates, "/model_states", self.on_models, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, ref_topic, self.on_ref, qos)
        if status_topic:
            sqos = QoSProfile(depth=10,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String, status_topic, self.on_status, sqos)

        self.initpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self.cli = None
        for name in ("/gazebo/set_entity_state", "/set_entity_state"):
            c = self.create_client(SetEntityState, name)
            if c.wait_for_service(timeout_sec=5.0):
                self.cli = c
                break
        if self.cli is None:
            raise RuntimeError("找不到 set_entity_state 服务")
        self.action = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_timer(0.1, self.log_pose)

        # planner action client：每 2s 用机器人当前位置拉完整剩余路径，
        # 绕开 Nav2 BT 中间环节对 /plan 的截断（IsGoalNearby / TruncatePathLocal）
        if use_planner_action:
            self._planner_client = ActionClient(
                self, ComputePathToPose, "compute_path_to_pose")

    # ---------- 回调 ----------
    def on_models(self, msg):
        if self.model in msg.name:
            p = msg.pose[msg.name.index(self.model)]
            self.truth = (p.position.x, p.position.y, p.orientation.w,
                          p.orientation.x, p.orientation.y, p.orientation.z)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)

    def set_ref_from_path_msg(self, msg):
        """Path 消息 → 存入 self.ref（供话题回调和 planner action 共用）。"""
        if len(msg.poses) < 2:
            return
        xy = np.array([[p.pose.position.x, p.pose.position.y]
                       for p in msg.poses])
        dense, s, heading, kappa = path_geometry(xy)
        assert len(heading) == len(kappa) == len(dense), \
            f"几何数组长度不一致 {len(heading)} vs {len(dense)}"
        self.ref = dict(xy=dense, s=s, heading=heading, kappa=kappa,
                        length=float(s[-1]))
        self.ref_length_max = max(getattr(self, "ref_length_max", 0.0),
                                  float(s[-1]))
        self.ref_updates += 1

    def on_ref(self, msg):
        # fixed / action 模式下不使用话题路径：
        #   - fixed: 每轮只保留起点→终点的固定参考路线（标准横向偏差口径）
        #   - action: 话题是 BT 截断后的短路径，会顶掉 action 的完整路径
        if self.fixed_ref or self.use_planner_action:
            return
        self.set_ref_from_path_msg(msg)

    def planner_path_blocking(self, start_xy, timeout=25.0):
        """同步调一次 ComputePathToPose，返回 Path（失败返回 None）。"""
        if self._planner_client is None:
            self._planner_client = ActionClient(
                self, ComputePathToPose, "compute_path_to_pose")
        if not self._planner_client.wait_for_server(timeout_sec=timeout):
            print("[planner] 固定参考：compute_path_to_pose 不可用", flush=True)
            return None
        g = ComputePathToPose.Goal()
        g.start = PoseStamped()
        g.start.header.frame_id = "map"
        g.start.header.stamp = self.get_clock().now().to_msg()
        g.start.pose.position.x = float(start_xy[0])
        g.start.pose.position.y = float(start_xy[1])
        g.start.pose.orientation.w = 1.0
        g.goal = PoseStamped()
        g.goal.header.frame_id = "map"
        g.goal.header.stamp = self.get_clock().now().to_msg()
        g.goal.pose.position.x = float(self.goal_pose[0])
        g.goal.pose.position.y = float(self.goal_pose[1])
        g.goal.pose.orientation.z = math.sin(self.goal_pose[2] / 2.0)
        g.goal.pose.orientation.w = math.cos(self.goal_pose[2] / 2.0)
        fut = self._planner_client.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            print("[planner] 固定参考：goal 未被接受", flush=True)
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        res = rf.result() if rf.done() else None
        if res is None:
            print("[planner] 固定参考：等待结果超时", flush=True)
            return None
        return res.result.path

    def _planner_request(self):
        """异步调 planner_server ComputePathToPose（start=机器人当前真值位置）。"""
        if not self.use_planner_action or self._planner_inflight:
            return
        if self.goal_pose is None or self.truth is None:
            return
        if not self._planner_client.server_is_ready():
            # 第一次可能 planner_server 还没完全 active，多等一会儿
            ok = self._planner_client.wait_for_server(timeout_sec=1.0)
            if not ok:
                print(f"[planner] server 未就绪，跳过本次调用", flush=True)
                return
        goal = ComputePathToPose.Goal()
        goal.start = PoseStamped()
        goal.start.header.frame_id = "map"
        goal.start.header.stamp = self.get_clock().now().to_msg()
        goal.start.pose.position.x = float(self.truth[0])
        goal.start.pose.position.y = float(self.truth[1])
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = float(self.goal_pose[0])
        goal.goal.pose.position.y = float(self.goal_pose[1])
        goal.goal.pose.orientation.z = math.sin(self.goal_pose[2] / 2.0)
        goal.goal.pose.orientation.w = math.cos(self.goal_pose[2] / 2.0)
        self._planner_inflight = True
        print(f"[planner] 发出 ComputePathToPose: start=({self.truth[0]:.2f},{self.truth[1]:.2f}) goal=({self.goal_pose[0]:.2f},{self.goal_pose[1]:.2f})", flush=True)
        fut = self._planner_client.send_goal_async(goal)
        fut.add_done_callback(self._planner_goal_cb)

    def _planner_goal_cb(self, fut):
        self._planner_inflight = False
        gh = fut.result()
        if gh is None:
            print(f"[planner] goal future 结果为 None", flush=True); return
        if not gh.accepted:
            print(f"[planner] goal 被拒绝 accepted={gh.accepted}", flush=True); return
        print(f"[planner] goal accepted，等待 result...", flush=True)
        rf = gh.get_result_async()
        rf.add_done_callback(self._planner_result_cb)

    def _planner_result_cb(self, fut):
        try:
            res = fut.result()
            path = res.result.path
            xy = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            if len(xy) >= 2:
                import numpy as np
                xy_arr = np.array(xy)
                seg = np.hypot(np.diff(xy_arr[:, 0]), np.diff(xy_arr[:, 1]))
                L = float(np.sum(seg))
                print(f"[planner] 收到路径 poses={len(xy)}, length={L:.2f}m, "
                      f"覆盖 self.ref (旧 length={self.ref['length'] if self.ref else 'None'})",
                      flush=True)
                self.set_ref_from_path_msg(path)
            else:
                print(f"[planner] 返回路径太短 poses={len(xy)}", flush=True)
        except Exception as ex:
            print(f"[planner] result 异常: {ex}", flush=True)

    def on_status(self, msg):
        try:
            self.smoother_msgs.append(json.loads(msg.data))
        except Exception:
            pass

    def truth_xy_yaw(self):
        if self.truth is None:
            return None
        x, y, qw, qx, qy, qz = self.truth
        yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                         1.0 - 2.0 * (qy * qy + qz * qz))
        return x, y, yaw

    def log_pose(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        xy_yaw = self.truth_xy_yaw()
        if xy_yaw is None:
            return
        # 定时调 planner action（2s 一次，用机器人当前真值位置拉完整剩余路径）
        if self.use_planner_action and not self.fixed_ref and \
                (t - self._last_planner_call >= 2.0):
            self._last_planner_call = t
            self._planner_request()
        amcl = None
        try:
            tr = self.tf.lookup_transform("map", "base_footprint",
                                          rclpy.time.Time(),
                                          timeout=Duration(seconds=0.02))
            tt = tr.transform.translation
            q = tr.transform.rotation
            ayaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            amcl = (tt.x, tt.y, ayaw)
        except Exception:
            pass
        e_y = None
        e_th = None
        ref_s = None
        kappa_ref = None
        if self.ref is not None:
            d = np.hypot(self.ref["xy"][:, 0] - xy_yaw[0],
                         self.ref["xy"][:, 1] - xy_yaw[1])
            k = int(np.argmin(d))
            h = float(self.ref["heading"][k])
            e_y = -math.sin(h) * (xy_yaw[0] - self.ref["xy"][k, 0]) + \
                math.cos(h) * (xy_yaw[1] - self.ref["xy"][k, 1])
            e_th = wrap(xy_yaw[2] - h)
            ref_s = float(self.ref["s"][k])
            kappa_ref = float(self.ref["kappa"][k])
        gap = static_gap(xy_yaw[0], xy_yaw[1], xy_yaw[2])
        if gap < self.min_static_gap:
            self.min_static_gap = gap
        v, w = self.cmd
        self.max_speed = max(self.max_speed, abs(v))
        if self._prev_v is not None and t > self._prev_v_t:
            self.max_accel = max(self.max_accel,
                                 (v - self._prev_v) / (t - self._prev_v_t))
        self._prev_v, self._prev_v_t = v, t
        self.rows.append({
            "t": t, "x": xy_yaw[0], "y": xy_yaw[1], "yaw": xy_yaw[2],
            "amcl": amcl, "gap": gap, "v": v, "w": w,
            "e_y": e_y, "e_th": e_th, "ref_s": ref_s, "kappa_ref": kappa_ref,
        })

    # ---------- 传送 / 初始位姿 / 导航 ----------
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
        if not self.cli.service_is_ready():
            self.cli.wait_for_service(timeout_sec=20.0)
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        if fut.result() is None or not fut.result().success:
            raise RuntimeError("传送失败: %s" % (fut.result(),))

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

    def clear_costmaps(self, timeout=8.0):
        """清空全局/局部代价地图，消除上一轮残留（自身足迹、遮挡产生的幽灵障碍）。"""
        if not hasattr(self, "_clear_clients"):
            self._clear_clients = []
            for name in ("global_costmap/clear_entirely_global_costmap",
                         "local_costmap/clear_entirely_local_costmap"):
                self._clear_clients.append(
                    self.create_client(Empty, name))
        for cli in self._clear_clients:
            if not cli.wait_for_service(timeout_sec=timeout):
                print(f"[costmap] 服务不可用: {cli.srv_name}", flush=True)
                continue
            fut = cli.call_async(Empty.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        print("[costmap] 已清空全局/局部代价地图", flush=True)

    def navigate(self, goal):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(goal[0])
        g.pose.pose.position.y = float(goal[1])
        qx, qy, qz, qw = yaw_to_quat(goal[2])
        g.pose.pose.orientation.z = qz
        g.pose.pose.orientation.w = qw

        self.action.wait_for_server(timeout_sec=30.0)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        fut = self.action.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return {"success": False, "reason": "goal rejected"}
        deadline = self.get_clock().now() + Duration(seconds=self.timeout)
        deadline_wall = time.monotonic() + self.timeout * 1.5 + 30.0
        res_fut = gh.get_result_async()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.get_clock().now() >= deadline or \
                    time.monotonic() >= deadline_wall:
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

    # ---------- 结果 ----------
    def save_run(self, csv_path, start, goal, nav_res):
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "yaw", "amcl_x", "amcl_y", "amcl_yaw",
                        "static_gap", "v_cmd", "w_cmd", "e_y", "e_theta_deg",
                        "ref_s"])
            for r in self.rows:
                line = ["%.3f" % r["t"], "%.4f" % r["x"], "%.4f" % r["y"],
                        "%.4f" % r["yaw"]]
                line += (["%.4f" % v for v in r["amcl"]] if r["amcl"]
                         else ["", "", ""])
                line += ["%.4f" % r["gap"], "%.4f" % r["v"], "%.4f" % r["w"]]
                line += (["%.4f" % r["e_y"], "%.3f" % math.degrees(r["e_th"])]
                         if r["e_y"] is not None else ["", ""])
                line += ["%.3f" % r["ref_s"]] if r["ref_s"] is not None else [""]
                w.writerow(line)

        s = dict(nav_res)
        s["start"] = list(start)
        s["goal"] = list(goal)
        s["ref_updates"] = self.ref_updates
        s["smoother_updates"] = len(self.smoother_msgs)
        if self.smoother_msgs:
            s["smoother_last"] = self.smoother_msgs[-1]
            devs = [m.get("deviation", 0.0) for m in self.smoother_msgs
                    if "deviation" in m]
            if devs:
                s["smoother_deviation_mean_m"] = round(
                    sum(devs) / len(devs), 4)
        if self.min_static_gap < float("inf"):
            s["min_static_gap_m"] = round(self.min_static_gap, 3)
        s["max_speed_m_s"] = round(self.max_speed, 3)
        s["max_accel_m_s2"] = round(self.max_accel, 3)
        if self.rows:
            path = 0.0
            prev = (self.rows[0]["x"], self.rows[0]["y"])
            for r in self.rows[1:]:
                path += math.hypot(r["x"] - prev[0], r["y"] - prev[1])
                prev = (r["x"], r["y"])
            xy1 = (self.rows[-1]["x"], self.rows[-1]["y"])
            s["truth_final"] = [round(xy1[0], 3), round(xy1[1], 3)]
            s["truth_path_m"] = round(path, 2)
            s["goal_error_m"] = round(
                math.hypot(xy1[0] - goal[0], xy1[1] - goal[1]), 3)
            s["goal_yaw_err_deg"] = round(math.degrees(abs(wrap(
                self.rows[-1]["yaw"] - goal[2]))), 1)
            amcl_rows = [r for r in self.rows if r["amcl"]]
            if amcl_rows:
                errs = [math.hypot(r["x"] - r["amcl"][0],
                                   r["y"] - r["amcl"][1]) for r in amcl_rows]
                s["amcl_err_max_m"] = round(max(errs), 3)
                s["amcl_err_final_m"] = round(
                    math.hypot(amcl_rows[-1]["x"] - amcl_rows[-1]["amcl"][0],
                               amcl_rows[-1]["y"] - amcl_rows[-1]["amcl"][1]), 3)
            if self.t0 is not None:
                s["elapsed_sim_s"] = round(self.rows[-1]["t"] - self.t0, 1)
            # 横向 / 航向误差：只统计运动帧（|v|>0.03 m/s），
            # 排除终点原地对齐朝向、恢复性自旋等非跟踪阶段
            track = [r for r in self.rows
                     if r["e_y"] is not None and r["ref_s"] is not None]
            moving = [r for r in track if abs(r["v"]) > 0.03]
            if moving:
                ey = np.array([r["e_y"] for r in moving])
                eth = np.array([r["e_th"] for r in moving])
                rs = np.array([r["ref_s"] for r in moving])
                kappa = np.array([r["kappa_ref"] for r in moving])
                settled = rs > 1.0
                straight = settled & (np.abs(kappa) < 0.1)
                s["track_samples"] = int(len(track))
                s["moving_samples"] = int(len(moving))
                s["e_y_rms_m"] = round(float(np.sqrt(np.mean(ey ** 2))), 4)
                s["e_y_max_m"] = round(float(np.max(np.abs(ey))), 4)
                s["e_y_settled_rms_m"] = round(float(np.sqrt(
                    np.mean(ey[settled] ** 2))), 4) if np.any(settled) else None
                s["straight_e_y_rms_m"] = round(float(np.sqrt(
                    np.mean(ey[straight] ** 2))), 4) if np.any(straight) else None
                s["straight_e_y_max_m"] = round(float(np.max(
                    np.abs(ey[straight]))), 4) if np.any(straight) else None
                s["e_theta_rms_deg"] = round(float(np.degrees(
                    np.sqrt(np.mean(eth ** 2)))), 2)
                s["e_theta_max_deg"] = round(float(np.degrees(
                    np.max(np.abs(eth)))), 2)
                s["ref_length_m"] = round(
                    float(self.ref["length"]), 2) if self.ref else None
                s["ref_length_max_m"] = round(
                    float(getattr(self, "ref_length_max", 0.0)), 2)
        return s


def append_progress(path, label, idx, total, s):
    ts = time.strftime("%Y-%m-%d %H:%M:%S")
    if s.get("success"):
        result = "成功"
    elif "timeout" in str(s.get("reason", "")).lower():
        result = "超时"
    else:
        result = str(s.get("reason") or "失败")
    note = "用时 %s s" % s.get("elapsed_sim_s", "-")
    if s.get("goal_yaw_err_deg") is not None:
        note += "，末朝向差 %.1f°" % s["goal_yaw_err_deg"]
    if s.get("e_y_rms_m") is not None:
        note += "，e_y RMS %.3f m / max %.3f m" % (
            s["e_y_rms_m"], s["e_y_max_m"])
    if s.get("e_theta_rms_deg") is not None:
        note += "，e_theta RMS %.1f°" % s["e_theta_rms_deg"]
    with open(path, "a", encoding="utf-8") as f:
        f.write("%s | %s | 轮次 %d/%d | %s | 终点误差 %s | 最小间距 %s | %s\n" % (
            ts, label, idx, total, result,
            ("%.3f m" % s["goal_error_m"]) if s.get("goal_error_m") is not None
            else "-",
            ("%.3f m" % s["min_static_gap_m"])
            if s.get("min_static_gap_m") is not None else "-", note))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="diff_chassis")
    ap.add_argument("--start", nargs=3, type=float, required=True)
    ap.add_argument("--goal", nargs=3, type=float, required=True)
    ap.add_argument("--runs", type=int, default=5)
    ap.add_argument("--perturb", type=float, default=0.05)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--csv", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=240.0)
    ap.add_argument("--ref-topic", default="/plan")
    ap.add_argument("--status-topic", default="/pathtrack/smoother_status")
    ap.add_argument("--progress", default="")
    ap.add_argument("--label", default="")
    ap.add_argument("--use-planner-action", action="store_true",
                    help="绕开 BT 中间环节，每 2s 直接调 planner_server "
                         "ComputePathToPose 拉完整剩余路径（用于 baseline 组 /plan 话题被截断的场景）")
    ap.add_argument("--fixed-ref", action="store_true",
                    help="每轮开始时用 ComputePathToPose 拉一次起点→终点的固定参考路线，"
                         "全程以它为基准计算 e_y / e_theta（标准横向偏差口径）")
    a = ap.parse_args()

    rng = random.Random(a.seed)
    rclpy.init()
    node = NavTest(a.model, a.timeout, a.ref_topic, a.status_topic,
                   use_planner_action=a.use_planner_action,
                   goal_pose=tuple(a.goal), fixed_ref=a.fixed_ref)
    print(f"=== nav_test_pt 启动: use_planner_action={a.use_planner_action} "
          f"fixed_ref={a.fixed_ref} ref_topic={a.ref_topic} goal={a.goal} ===",
          flush=True)

    t_wait = time.time()
    while node.truth is None and time.time() - t_wait < 30.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.truth is None:
        raise SystemExit("30 s 内未收到 /model_states 真值")
    time.sleep(1.0)

    summaries = []
    for i in range(1, a.runs + 1):
        dx = rng.uniform(-a.perturb, a.perturb)
        dy = rng.uniform(-a.perturb, a.perturb)
        dyaw = rng.uniform(-0.1, 0.1)
        start = (a.start[0] + dx, a.start[1] + dy, a.start[2] + dyaw)
        node.rows = []
        node.ref = None
        node.ref_updates = 0
        node.ref_length_max = 0.0
        node.smoother_msgs = []
        node.min_static_gap = float("inf")
        node.max_speed = 0.0
        node.max_accel = 0.0
        node._prev_v = None
        node._prev_v_t = None
        node._last_planner_call = -999.0
        node._planner_inflight = False
        node.teleport(*start)
        node.send_initial_pose(start[0], start[1], start[2])
        time.sleep(3.0)          # AMCL 收敛
        node.clear_costmaps()    # 清掉上一轮残留栅格，避免本轮规划被幽灵障碍逼出绕行
        time.sleep(3.0)          # 让扫描把机器人自身位置重新标定干净
        node.rows = []
        # 固定参考路线：起点→终点规划一次，全程使用（三组口径一致）
        if a.fixed_ref:
            t_end = time.time() + 5.0
            while node.truth is None and time.time() < t_end:
                rclpy.spin_once(node, timeout_sec=0.1)
            p = node.planner_path_blocking((node.truth[0], node.truth[1]))
            if p is None:
                raise SystemExit("固定参考路线规划失败")
            node.set_ref_from_path_msg(p)
            print(f"[ref] 固定参考路线: poses={len(p.poses)}, "
                  f"length={node.ref['length']:.2f} m", flush=True)
            node.rows = []
        nav_res = node.navigate(a.goal)
        rclpy.spin_once(node, timeout_sec=0.5)
        s = node.save_run("%s_run%d.csv" % (a.csv, i), start, a.goal, nav_res)
        s["run"] = i
        s["seed"] = a.seed
        summaries.append(s)
        print("run %d/%d: %s" % (i, a.runs, json.dumps(s, ensure_ascii=False)),
              flush=True)
        if a.progress:
            append_progress(a.progress, a.label or a.csv, i, a.runs, s)

    ok = [s for s in summaries if s["success"]]
    agg = {
        "runs": len(summaries),
        "success": len(ok),
        "success_rate": round(len(ok) / len(summaries), 2),
        "goal_error_m_mean": round(
            sum(s["goal_error_m"] for s in ok) / len(ok), 3) if ok else None,
        "goal_error_m_max": max((s["goal_error_m"] for s in ok), default=None),
        "goal_yaw_err_deg_max": max(
            (s["goal_yaw_err_deg"] for s in ok), default=None),
        "elapsed_sim_s_mean": round(
            sum(s["elapsed_sim_s"] for s in ok) / len(ok), 1) if ok else None,
        "truth_path_m_mean": round(
            sum(s["truth_path_m"] for s in ok) / len(ok), 2) if ok else None,
        "e_y_rms_m_mean": round(
            sum(s.get("e_y_rms_m", 0.0) for s in ok) / len(ok), 4) if ok else None,
        "e_y_max_m_max": max((s.get("e_y_max_m", 0.0) for s in ok),
                             default=None),
        "straight_e_y_max_m_max": max(
            (s.get("straight_e_y_max_m") or 0.0 for s in ok), default=None),
        "e_theta_rms_deg_mean": round(
            sum(s.get("e_theta_rms_deg", 0.0) for s in ok) / len(ok), 2)
        if ok else None,
        "e_theta_max_deg_max": max(
            (s.get("e_theta_max_deg", 0.0) for s in ok), default=None),
        "amcl_err_final_m_mean": round(
            sum(s.get("amcl_err_final_m", 0.0) for s in ok) / len(ok), 3)
        if ok else None,
        "min_static_gap_m_min": min(
            (s.get("min_static_gap_m", 9.99) for s in summaries), default=None),
        "max_speed_m_s_max": max(
            (s.get("max_speed_m_s", 0.0) for s in summaries), default=None),
        "recoveries": 0,
    }
    agg["truth_reached"] = sum(
        1 for s in summaries if s.get("goal_error_m", 9) <= 0.15)
    out = {"aggregate": agg, "runs": summaries}
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print("AGGREGATE", json.dumps(agg, ensure_ascii=False), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
