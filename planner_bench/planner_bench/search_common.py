"""Dijkstra / A* 共用的栅格搜索工具。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import List, Sequence, Tuple

from .grid_map import GridMap

# (dr, dc, 代价, 是否为对角)
MOVES = (
    (1, 0, 1.0, False),
    (-1, 0, 1.0, False),
    (0, 1, 1.0, False),
    (0, -1, 1.0, False),
    (1, 1, math.sqrt(2.0), True),
    (1, -1, math.sqrt(2.0), True),
    (-1, 1, math.sqrt(2.0), True),
    (-1, -1, math.sqrt(2.0), True),
)


@dataclass
class PlanResult:
    planner: str
    success: bool
    path: List[Tuple[float, float]] = field(default_factory=list)
    expansions: int = 0
    elapsed_ms: float = 0.0
    message: str = ""


def resolve_endpoints(grid: GridMap, start, goal, snap_radius: float = 1.0):
    """将请求的起终点吸附到最近可通行格心，返回 (start_xy, goal_xy, 起格, 终格)。"""
    s = grid.nearest_free(start, max_radius=snap_radius)
    g = grid.nearest_free(goal, max_radius=snap_radius)
    if s is None or g is None:
        return None, None, None, None
    return s, g, grid.world_to_cell(s), grid.world_to_cell(g)


def reconstruct_path(parent: Sequence[int], start_idx: int, goal_idx: int,
                     width: int) -> List[Tuple[float, float]]:
    """根据父节点索引链还原格子序列（索引 = row * width + col）。"""
    cells = []
    idx = goal_idx
    while idx != -1:
        cells.append((idx // width, idx % width))
        if idx == start_idx:
            break
        idx = parent[idx]
    cells.reverse()
    return cells


def cells_to_world(grid: GridMap, cells, start_xy, goal_xy):
    """格子链转世界折线，首尾替换为精确起终点。"""
    if not cells:
        return []
    pts = [grid.cell_to_world(r, c) for r, c in cells]
    pts[0] = (float(start_xy[0]), float(start_xy[1]))
    pts[-1] = (float(goal_xy[0]), float(goal_xy[1]))
    return pts


class Timer:
    def __init__(self):
        self.t0 = 0.0

    def __enter__(self):
        self.t0 = time.perf_counter()
        return self

    def __exit__(self, *exc):
        self.elapsed_ms = (time.perf_counter() - self.t0) * 1000.0
        return False
