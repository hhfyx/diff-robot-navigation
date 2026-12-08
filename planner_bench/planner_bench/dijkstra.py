"""自实现 Dijkstra 全局规划器（8 邻域栅格，均匀代价）。"""

from __future__ import annotations

import heapq

import numpy as np

from .grid_map import GridMap
from .search_common import (MOVES, PlanResult, Timer, cells_to_world,
                            reconstruct_path, resolve_endpoints)


def plan(grid: GridMap, start, goal) -> PlanResult:
    """在膨胀栅格上求最短路。节点扩展数 = 出堆并完成松弛的格子数。"""
    s_xy, g_xy, s_cell, g_cell = resolve_endpoints(grid, start, goal)
    if s_xy is None or g_xy is None:
        return PlanResult("Dijkstra", False, message="起终点附近无可通行格")

    h, w = grid.height, grid.width
    n = h * w
    sr, sc = s_cell
    gr, gc = g_cell
    start_idx = sr * w + sc
    goal_idx = gr * w + gc

    g_cost = np.full(n, np.inf, dtype=np.float64)
    parent = np.full(n, -1, dtype=np.int64)
    closed = np.zeros(n, dtype=bool)
    g_cost[start_idx] = 0.0

    counter = 0
    heap = [(0.0, counter, sr, sc)]
    expansions = 0
    res = grid.resolution

    timer = Timer()
    with timer:
        found = False
        while heap:
            cur_g, _, r, c = heapq.heappop(heap)
            idx = r * w + c
            if closed[idx]:
                continue
            closed[idx] = True
            expansions += 1
            if idx == goal_idx:
                found = True
                break

            for dr, dc, step_cost, diagonal in MOVES:
                nr, nc = r + dr, c + dc
                if not grid.is_free_cell(nr, nc):
                    continue
                # 禁止贴角斜穿：两个正交邻格也必须可通行
                if diagonal and not (grid.is_free_cell(r + dr, c)
                                     and grid.is_free_cell(r, c + dc)):
                    continue
                nidx = nr * w + nc
                if closed[nidx]:
                    continue
                ng = cur_g + step_cost
                if ng + 1e-12 < g_cost[nidx]:
                    g_cost[nidx] = ng
                    parent[nidx] = idx
                    counter += 1
                    heapq.heappush(heap, (ng, counter, nr, nc))

    if not found:
        return PlanResult("Dijkstra", False, expansions=expansions,
                          elapsed_ms=timer.elapsed_ms, message="无可行路径")

    cells = reconstruct_path(parent, start_idx, goal_idx, w)
    path = cells_to_world(grid, cells, s_xy, g_xy)
    return PlanResult("Dijkstra", True, path=path, expansions=expansions,
                      elapsed_ms=timer.elapsed_ms)
