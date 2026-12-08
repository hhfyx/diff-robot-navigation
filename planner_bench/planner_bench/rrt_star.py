"""自实现 RRT* 全局规划器（连续空间采样式，带父节点重选与邻域重连）。"""

from __future__ import annotations

import math
from typing import List

import numpy as np

from .grid_map import GridMap
from .search_common import PlanResult, Timer, resolve_endpoints


def _dist(a, b) -> float:
    return float(math.hypot(a[0] - b[0], a[1] - b[1]))


def plan(grid: GridMap, start, goal, step: float = 0.25, goal_bias: float = 0.10,
         search_radius: float = 0.80, max_iter: int = 3000,
         goal_tol: float = 0.30, seed: int = 0) -> PlanResult:
    """固定迭代预算的 RRT*。

    节点扩展数定义为树中节点总数（即有效扩展次数）。返回当前迭代预算内
    找到的最低代价解；固定随机种子可复现。
    """
    s_xy, g_xy, _, _ = resolve_endpoints(grid, start, goal)
    if s_xy is None or g_xy is None:
        return PlanResult("RRT*", False, message="起终点附近无可通行格")

    start_pt = np.asarray(s_xy, dtype=float)
    goal_pt = np.asarray(g_xy, dtype=float)
    xmin, ymin, xmax, ymax = grid.bounds
    rng = np.random.default_rng(seed)

    nodes: List[np.ndarray] = [start_pt]
    parent: List[int] = [-1]
    cost: List[float] = [0.0]
    best_goal_idx = -1
    best_goal_cost = float("inf")

    timer = Timer()
    with timer:
        for _ in range(max_iter):
            if rng.random() < goal_bias:
                q = goal_pt.copy()
            else:
                q = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
            if not grid.is_free_world(q):
                continue

            arr = np.asarray(nodes)
            d = np.hypot(arr[:, 0] - q[0], arr[:, 1] - q[1])
            i_near = int(np.argmin(d))
            base = arr[i_near]
            seg = _dist(base, q)
            if seg < 1e-9:
                continue
            q_new = q if seg <= step else base + (q - base) / seg * step
            if not grid.segment_free(base, q_new):
                continue

            # ---- 选择代价最小的可连接父节点
            dn = np.hypot(arr[:, 0] - q_new[0], arr[:, 1] - q_new[1])
            neighbors = np.flatnonzero(dn <= search_radius)
            cost_arr = np.asarray(cost)
            order = neighbors[np.argsort(cost_arr[neighbors] + dn[neighbors])]
            best_parent = i_near
            best_new_cost = cost[i_near] + _dist(base, q_new)
            for j in order:
                cand = cost[j] + dn[j]
                if cand >= best_new_cost:
                    break
                if grid.segment_free(arr[j], q_new):
                    best_parent = int(j)
                    best_new_cost = float(cand)
                    break

            new_idx = len(nodes)
            nodes.append(q_new)
            parent.append(best_parent)
            cost.append(best_new_cost)

            # ---- 邻域重连
            for j in neighbors:
                cand = best_new_cost + dn[j]
                if cand + 1e-9 < cost[j] and grid.segment_free(q_new, arr[j]):
                    parent[j] = new_idx
                    cost[j] = float(cand)

            # ---- 尝试连接目标
            dg = _dist(q_new, goal_pt)
            if (dg <= goal_tol and best_new_cost + dg < best_goal_cost
                    and grid.segment_free(q_new, goal_pt)):
                best_goal_cost = best_new_cost + dg
                best_goal_idx = new_idx

    if best_goal_idx < 0:
        return PlanResult("RRT*", False, expansions=len(nodes),
                          elapsed_ms=timer.elapsed_ms, message="未找到可行路径")

    cells = []
    idx = best_goal_idx
    while idx != -1:
        cells.append(tuple(map(float, nodes[idx])))
        idx = parent[idx]
    cells.reverse()
    if _dist(cells[-1], g_xy) > 1e-9:
        cells.append(tuple(map(float, g_xy)))
    return PlanResult("RRT*", True, path=cells, expansions=len(nodes),
                      elapsed_ms=timer.elapsed_ms,
                      message="cost=%.3f m" % best_goal_cost)
