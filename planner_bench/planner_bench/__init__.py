"""离线全局路径规划算法库（不依赖 ROS / Nav2）。

提供栅格地图加载、碰撞检测，以及 Dijkstra / A* / RRT* 三种自实现规划器。
"""

from .grid_map import GridMap, load_grid_map
from .metrics import (
    polyline_length,
    resample_path,
    shortcut_path,
    smooth_path,
    curvature_change_sum,
)

__all__ = [
    "GridMap",
    "load_grid_map",
    "polyline_length",
    "resample_path",
    "shortcut_path",
    "smooth_path",
    "curvature_change_sum",
]
