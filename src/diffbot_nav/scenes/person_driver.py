#!/usr/bin/env python3
"""随机行人驱动节点（实验用）。

行为：
  - 按 geometry.json 的静态几何 + 家具构建 0.05 m 可行走栅格（人的半径 0.22 m
    再留 margin，因此不会贴墙/穿家具）；
  - 每个行人随机选同连通区内的目标点，A* 规划路径，按随机速度（每段重抽）
    行走；到点后随机停留 0~pause_max 秒，再选下一个目标；
  - 卡住 2 s 自动放弃当前目标重选。

用法:
    python3 person_driver.py --scene restaurant \
        --names person_a,person_b,person_c --seed 42
"""
import argparse
import heapq
import json
import math
import os
import random

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node

PERSON_R = 0.22
RES = 0.05


class Grid:
    def __init__(self, geo, margin=0.10):
        self.margin = margin
        hx, hy = geo["room"]["hx"], geo["room"]["hy"]
        self.b = (-hx, hx, -hy, hy)
        x0, x1, y0, y1 = self.b
        self.nx = int(round((x1 - x0) / RES))
        self.ny = int(round((y1 - y0) / RES))
        occ = np.zeros((self.ny, self.nx), dtype=bool)
        for d in geo["static_rects"]:
            self._rect(occ, d["cx"], d["cy"], d["sx"], d["sy"])
        for d in geo["static_circles"]:
            self._circ(occ, d["cx"], d["cy"], d["r"])
        for d in geo.get("dynamic_furniture", []):
            x, y = d.get("start", d.get("moved"))
            sx, sy = d.get("size", [0.4, 0.4])
            self._rect(occ, x, y, sx, sy)
        from scipy.ndimage import distance_transform_edt
        self.clear = distance_transform_edt(~occ) * RES
        self.walk = self.clear >= (PERSON_R + margin)
        self.occ = occ
        self.labels = None

    def _rect(self, occ, cx, cy, sx, sy):
        x0, x1, y0, y1 = self.b
        c0 = max(0, int(math.floor((cx - sx / 2 - x0) / RES)))
        c1 = min(self.nx, int(math.ceil((cx + sx / 2 - x0) / RES)))
        r0 = max(0, int(math.floor((cy - sy / 2 - y0) / RES)))
        r1 = min(self.ny, int(math.ceil((cy + sy / 2 - y0) / RES)))
        occ[r0:r1, c0:c1] = True

    def _circ(self, occ, cx, cy, r):
        x0, x1, y0, y1 = self.b
        x0_, y0_ = self.b[0], self.b[2]
        d = max(1, int(math.ceil(r / RES)))
        ic = int((cx - x0_) / RES)
        ir = int((cy - y0_) / RES)
        for rr in range(max(0, ir - d), min(self.ny, ir + d + 1)):
            for cc in range(max(0, ic - d), min(self.nx, ic + d + 1)):
                if math.hypot((cc + 0.5) * RES + x0_ - cx,
                              (rr + 0.5) * RES + y0_ - cy) <= r:
                    occ[rr, cc] = True

    def cell(self, x, y):
        c = int((x - self.b[0]) / RES)
        r = int((y - self.b[2]) / RES)
        return max(0, min(self.ny - 1, r)), max(0, min(self.nx - 1, c))

    def xy(self, r, c):
        return (c + 0.5) * RES + self.b[0], (r + 0.5) * RES + self.b[2]

    def nearest_walkable(self, r, c, rad=20):
        best, bd = None, 1e9
        for rr in range(max(0, r - rad), min(self.ny, r + rad + 1)):
            for cc in range(max(0, c - rad), min(self.nx, c + rad + 1)):
                if self.walk[rr, cc]:
                    d = (rr - r) ** 2 + (cc - c) ** 2
                    if d < bd:
                        bd, best = d, (rr, cc)
        return best

    def component(self, start):
        if self.labels is None:
            self.labels = np.zeros(self.walk.shape, dtype=np.int32)
            cur = 0
            for r0 in range(self.ny):
                for c0 in range(self.nx):
                    if not self.walk[r0, c0] or self.labels[r0, c0]:
                        continue
                    cur += 1
                    stack = [(r0, c0)]
                    self.labels[r0, c0] = cur
                    while stack:
                        r, c = stack.pop()
                        for dr in (-1, 0, 1):
                            for dc in (-1, 0, 1):
                                rr, cc = r + dr, c + dc
                                if 0 <= rr < self.ny and 0 <= cc < self.nx \
                                        and self.walk[rr, cc] \
                                        and not self.labels[rr, cc]:
                                    self.labels[rr, cc] = cur
                                    stack.append((rr, cc))
        r, c = start
        return self.labels[r, c]

    def astar(self, s, g):
        ny, nx = self.walk.shape
        inf = 1e18
        dist = np.full((ny, nx), inf)
        prev = {}
        sr, sc = s
        gr, gc = g
        dist[sr, sc] = 0.0
        pq = [(0.0, 0.0, sr, sc)]   # (f, g, r, c)
        while pq:
            f, d, r, c = heapq.heappop(pq)
            if (r, c) == (gr, gc):
                break
            if d > dist[r, c]:
                continue
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    rr, cc = r + dr, c + dc
                    if not (0 <= rr < ny and 0 <= cc < nx) or not self.walk[rr, cc]:
                        continue
                    # 斜向不允许贴角穿过
                    if dr and dc and not (self.walk[r + dr, c] and self.walk[r, c + dc]):
                        continue
                    step = math.hypot(dr, dc) * RES
                    nd = d + step
                    if nd < dist[rr, cc]:
                        dist[rr, cc] = nd
                        prev[(rr, cc)] = (r, c)
                        h = math.hypot(rr - gr, cc - gc) * RES
                        heapq.heappush(pq, (nd + h, nd, rr, cc))
        if dist[gr, gc] >= inf:
            return None
        path = [(gr, gc)]
        cur = (gr, gc)
        while cur in prev:
            cur = prev[cur]
            path.append(cur)
        path.reverse()
        return [self.xy(r, c) for r, c in path]


class Person:
    def __init__(self, node, name, grid, rng, vmin, vmax, pause_max, debug=False):
        self.node = node
        self.name = name
        self.grid = grid
        self.rng = rng
        self.debug = debug
        self.vmin, self.vmax = vmin, vmax
        self.pause_max = pause_max
        self.path = []
        self.idx = 0
        self.speed = rng.uniform(vmin, vmax)
        self.pause_until = 0.0
        self.pub = node.create_publisher(Twist, "/%s/cmd_vel" % name, 10)
        self.pos = None
        self.last_move_pos = None
        self.last_move_t = 0.0
        self.state = "pick"
        self.target = None

    def pick_goal(self, now):
        gr, gc = self.grid.cell(*self.pos) if self.pos else (0, 0)
        start = self.grid.nearest_walkable(gr, gc)
        if start is None:
            return
        comp = self.grid.component(start)
        cand = np.argwhere(self.grid.labels == comp)
        for _ in range(200):
            r, c = cand[self.rng.randrange(len(cand))]
            gx, gy = self.grid.xy(r, c)
            d = math.hypot(gx - self.pos[0], gy - self.pos[1])
            if 1.2 <= d <= 7.0:
                path = self.grid.astar(start, (r, c))
                if path:
                    self.path = path
                    self.idx = 1
                    self.speed = self.rng.uniform(self.vmin, self.vmax)
                    self.state = "walk"
                    if self.debug:
                        self.node.get_logger().info(
                            "%s goal (%.2f,%.2f) path %d, v=%.2f" % (
                                self.name, gx, gy, len(path), self.speed))
                    return
                elif self.debug:
                    self.node.get_logger().warn("%s astar fail -> (%.2f,%.2f)" % (
                        self.name, gx, gy))
        if self.debug:
            self.node.get_logger().warn("%s no goal from (%s)" % (
                self.name, self.pos))
        self.state = "pick"

    def step(self, now):
        if self.pos is None:
            return
        if self.state == "pause":
            if now >= self.pause_until:
                self.state = "pick"
            self.pub.publish(Twist())
            return
        if self.state == "pick":
            self.pick_goal(now)
            self.pub.publish(Twist())
            return
        # walk
        if self.idx >= len(self.path):
            self.state = "pause"
            self.pause_until = now + self.rng.uniform(0.0, self.pause_max)
            self.pub.publish(Twist())
            return
        gx, gy = self.path[self.idx]
        dx, dy = gx - self.pos[0], gy - self.pos[1]
        if math.hypot(dx, dy) < 0.10:
            self.idx += 1
            return
        # 前视：跳过已接近的点
        while self.idx + 1 < len(self.path):
            nx_, ny_ = self.path[self.idx + 1]
            if math.hypot(nx_ - self.pos[0], ny_ - self.pos[1]) < 0.35:
                self.idx += 1
            else:
                break
        gx, gy = self.path[self.idx]
        dx, dy = gx - self.pos[0], gy - self.pos[1]

        # 卡住检测
        if self.last_move_pos is None or \
                math.hypot(self.pos[0] - self.last_move_pos[0],
                           self.pos[1] - self.last_move_pos[1]) > 0.05:
            self.last_move_pos = self.pos
            self.last_move_t = now
        elif now - self.last_move_t > 2.0:
            self.state = "pick"
            self.last_move_t = now
            return

        # planar_move 是速度接口：直接给世界系速度方向，同时把朝向转过去
        vx, vy = dx / max(1e-6, math.hypot(dx, dy)), dy / max(1e-6, math.hypot(dx, dy))
        cmd = Twist()
        cmd.linear.x = vx * self.speed
        cmd.linear.y = vy * self.speed
        cmd.angular.z = 0.0
        self.pub.publish(cmd)


class Driver(Node):
    def __init__(self, scene, names, seed, vmin, vmax, pause_max, geo_path,
                 debug=False):
        super().__init__("person_random_driver")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        with open(geo_path, encoding="utf-8") as f:
            geo = json.load(f)
        self.grid = Grid(geo)
        self.rng = random.Random(seed)
        self.persons = [Person(self, n, self.grid, self.rng, vmin, vmax,
                               pause_max, debug)
                        for n in names]
        self.create_subscription(ModelStates, "/model_states", self.on_models, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info("行人驱动已启动: %s, seed=%d, grid=%dx%d" % (
            ",".join(names), seed, self.grid.nx, self.grid.ny))

    def on_models(self, msg):
        poses = {n: (p.position.x, p.position.y) for n, p in zip(msg.name, msg.pose)}
        for p in self.persons:
            if p.name in poses:
                p.pos = poses[p.name]

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        for p in self.persons:
            p.step(now)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--names", required=True)
    ap.add_argument("--geo", default="")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--vmin", type=float, default=0.18)
    ap.add_argument("--vmax", type=float, default=0.45)
    ap.add_argument("--pause-max", type=float, default=3.0)
    ap.add_argument("--debug", action="store_true")
    a = ap.parse_args()
    geo = a.geo or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                a.scene, "geometry.json")
    rclpy.init()
    node = Driver(a.scene, a.names.split(","), a.seed, a.vmin, a.vmax,
                  a.pause_max, geo, a.debug)
    try:
        rclpy.spin(node)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
