"""自实现 A* 全局规划器（8 邻域栅格，Octile 启发式）。"""

from __future__ import annotations

import heapq
import math

import numpy as np

from .grid_map import GridMap
from .search_common import (MOVES, PlanResult, Timer, cells_to_world,
                            reconstruct_path, resolve_endpoints)


def _octile(dr: int, dc: int) -> float:
    a, b = abs(dr), abs(dc)
    return (a + b) + (math.sqrt(2.0) - 2.0) * min(a, b)


def plan(grid: GridMap, start, goal) -> PlanResult:
    """A*：f = g + h，h 为可采纳的 Octile 距离，节点扩展数 = 出堆格子数。"""
    s_xy, g_xy, s_cell, g_cell = resolve_endpoints(grid, start, goal)
    if s_xy is None or g_xy is None:
        return PlanResult("A*", False, message="起终点附近无可通行格")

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
    h0 = _octile(sr - gr, sc - gc)
    heap = [(h0, h0, counter, sr, sc)]
    expansions = 0

    timer = Timer()
    with timer:
        found = False
        while heap:
            _, _, _, r, c = heapq.heappop(heap)
            idx = r * w + c
            if closed[idx]:
                continue
            closed[idx] = True
            expansions += 1
            if idx == goal_idx:
                found = True
                break

            cur_g = g_cost[idx]
            for dr, dc, step_cost, diagonal in MOVES:
                nr, nc = r + dr, c + dc
                if not grid.is_free_cell(nr, nc):
                    continue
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
                    hn = _octile(nr - gr, nc - gc)
                    counter += 1
                    heapq.heappush(heap, (ng + hn, hn, counter, nr, nc))

    if not found:
        return PlanResult("A*", False, expansions=expansions,
                          elapsed_ms=timer.elapsed_ms, message="无可行路径")

    cells = reconstruct_path(parent, start_idx, goal_idx, w)
    path = cells_to_world(grid, cells, s_xy, g_xy)
    return PlanResult("A*", True, path=path, expansions=expansions,
                      elapsed_ms=timer.elapsed_ms)
