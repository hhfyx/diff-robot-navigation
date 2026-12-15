"""路径几何基础设施：弧长、重采样、航向、曲率、净空与偏离。

本模块只依赖 numpy / scipy，不依赖 ROS，也不修改仓库内 planner_bench。
栅格语义直接从 planner_bench.grid_map.GridMap 构建 ObstacleField，
保证与规划阶段的安全判据（0.15 m 膨胀、未知区域视为障碍）完全一致。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

EPS = 1e-9


# ---------------------------------------------------------------- 基础运算
def wrap_angle(a):
    """把角度归一化到 [-pi, pi)。"""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def polyline_length(xy: np.ndarray) -> float:
    if len(xy) < 2:
        return 0.0
    return float(np.sum(np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))))


def cumulative_s(xy: np.ndarray) -> np.ndarray:
    if len(xy) == 0:
        return np.zeros(0)
    seg = np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))
    return np.concatenate(([0.0], np.cumsum(seg)))


def resample_arclength(xy: np.ndarray, step: float) -> np.ndarray:
    """按固定弧长重采样；返回 (N,2)，首尾点与输入一致。"""
    xy = np.asarray(xy, dtype=float)
    if len(xy) < 2:
        return xy.copy()
    s = cumulative_s(xy)
    total = float(s[-1])
    if total < EPS:
        return np.repeat(xy[:1], 2, axis=0)
    n = max(2, int(math.ceil(total / step)) + 1)
    s_new = np.linspace(0.0, total, n)
    x = np.interp(s_new, s, xy[:, 0])
    y = np.interp(s_new, s, xy[:, 1])
    # 端点强制对齐，避免插值误差
    x[0], y[0] = xy[0]
    x[-1], y[-1] = xy[-1]
    return np.column_stack((x, y))


def point_headings(xy: np.ndarray) -> np.ndarray:
    """每个点的切向角：用中心差分，端点用单侧差分。"""
    xy = np.asarray(xy, dtype=float)
    n = len(xy)
    if n < 2:
        return np.zeros(n)
    d = np.empty_like(xy)
    d[1:-1] = xy[2:] - xy[:-2]
    d[0] = xy[1] - xy[0]
    d[-1] = xy[-1] - xy[-2]
    return np.arctan2(d[:, 1], d[:, 0])


def menger_curvature(xy: np.ndarray) -> np.ndarray:
    """三点外接圆曲率（有符号，左正右负），端点复制相邻值。"""
    xy = np.asarray(xy, dtype=float)
    n = len(xy)
    k = np.zeros(n)
    if n < 3:
        return k
    a = xy[:-2]
    b = xy[1:-1]
    c = xy[2:]
    ab = np.hypot(*(b - a).T)
    bc = np.hypot(*(c - b).T)
    ca = np.hypot(*(a - c).T)
    cross = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - \
            (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    denom = ab * bc * ca
    safe = denom > 1e-12
    kk = np.zeros_like(denom)
    # 外接圆曲率 kappa = 4A/(abc)，三角形面积 A = |cross|/2，故系数为 2
    kk[safe] = 2.0 * cross[safe] / denom[safe]
    k[1:-1] = kk
    k[0], k[-1] = kk[0], kk[-1]
    return k


def curvature_change_sum(xy: np.ndarray, step: float = 0.05) -> float:
    """与 planner_bench.metrics.curvature_change_sum 完全一致的口径。"""
    rs = resample_arclength(xy, step)
    if len(rs) < 3:
        return 0.0
    d = np.diff(rs, axis=0)
    headings = np.arctan2(d[:, 1], d[:, 0])
    diffs = wrap_angle(np.diff(headings))
    return float(np.sum(np.abs(diffs)))


# ---------------------------------------------------------------- 路径对象
@dataclass
class Path:
    """平滑器与跟踪器共用的路径表示（见 INTERFACE.md §2）。"""

    xy: np.ndarray
    frame_id: str = "map"
    source: str = ""
    s: Optional[np.ndarray] = None
    heading: Optional[np.ndarray] = None
    curvature: Optional[np.ndarray] = None

    def __post_init__(self):
        xy = np.asarray(self.xy, dtype=float)
        if xy.ndim != 2 or xy.shape[1] != 2:
            raise ValueError("Path.xy 必须是 (N,2) 数组，实际 %r" % (xy.shape,))
        if len(xy) < 2:
            raise ValueError("Path 至少需要 2 个点")
        self.xy = np.ascontiguousarray(xy)

    @property
    def n(self) -> int:
        return len(self.xy)

    @property
    def length(self) -> float:
        if self.s is None:
            return polyline_length(self.xy)
        return float(self.s[-1])

    @property
    def start(self) -> np.ndarray:
        return self.xy[0]

    @property
    def goal(self) -> np.ndarray:
        return self.xy[-1]

    def with_geometry(self, step: float = 0.01) -> "Path":
        """按固定弧长重采样并附加 s / heading / curvature，返回新对象。"""
        xy = resample_arclength(self.xy, step)
        self.xy = xy
        self.s = cumulative_s(xy)
        self.heading = point_headings(xy)
        self.curvature = menger_curvature(xy)
        return self

    def index_at_s(self, target_s: float) -> int:
        if self.s is None:
            raise RuntimeError("Path 尚未附加几何，先调用 with_geometry()")
        return int(np.clip(np.searchsorted(self.s, target_s), 0, self.n - 1))

    def tangent(self, idx: int) -> np.ndarray:
        h = self.heading[idx]
        return np.array([math.cos(h), math.sin(h)])

    def left_normal(self, idx: int) -> np.ndarray:
        return np.array([-math.sin(self.heading[idx]), math.cos(self.heading[idx])])


# ---------------------------------------------------------------- 障碍场
@dataclass
class ObstacleField:
    """由 GridMap 派生的净空查询：距离变换 + 通道判定。"""

    origin: Tuple[float, float]
    resolution: float
    inflate_radius: float
    blocked: np.ndarray                 # True = 不可通行（已膨胀）
    occupied: np.ndarray                # True = 原始占据
    dist_blocked: np.ndarray = field(repr=False)
    dist_occupied: np.ndarray = field(repr=False)

    @classmethod
    def from_grid(cls, grid) -> "ObstacleField":
        res = float(grid.resolution)
        # distance_transform_edt 给出到最近“零元素”的格数，故对 ~mask 求距离
        d_blocked = ndimage.distance_transform_edt(~grid.data) * res
        d_occ = ndimage.distance_transform_edt(~grid.occupied) * res
        return cls(
            origin=(float(grid.origin[0]), float(grid.origin[1])),
            resolution=res,
            inflate_radius=float(grid.inflate_radius),
            blocked=np.asarray(grid.data, dtype=bool),
            occupied=np.asarray(grid.occupied, dtype=bool),
            dist_blocked=d_blocked,
            dist_occupied=d_occ,
        )

    @property
    def shape(self):
        return self.blocked.shape

    def cells(self, xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        xy = np.atleast_2d(np.asarray(xy, dtype=float))
        ox, oy = self.origin
        cols = np.floor((xy[:, 0] - ox) / self.resolution).astype(int)
        rows = np.floor((xy[:, 1] - oy) / self.resolution).astype(int)
        valid = ((rows >= 0) & (rows < self.shape[0]) &
                 (cols >= 0) & (cols < self.shape[1]))
        return rows, cols, valid

    def is_free(self, xy: np.ndarray) -> np.ndarray:
        rows, cols, valid = self.cells(xy)
        out = np.zeros(len(rows), dtype=bool)
        if np.any(valid):
            out[valid] = ~self.blocked[rows[valid], cols[valid]]
        return out

    def clearance(self, xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """返回到膨胀禁行区、原始占据格的最小距离（米，越界记 0）。"""
        rows, cols, valid = self.cells(xy)
        d_inf = np.zeros(len(rows))
        d_raw = np.zeros(len(rows))
        if np.any(valid):
            # 格心距离减半格，近似到障碍边界的距离
            d_inf[valid] = np.maximum(
                0.0, self.dist_blocked[rows[valid], cols[valid]] - 0.5 * self.resolution)
            d_raw[valid] = np.maximum(
                0.0, self.dist_occupied[rows[valid], cols[valid]] - 0.5 * self.resolution)
        return d_inf, d_raw


# ---------------------------------------------------------------- 偏离度量
class PolylineDistance:
    """到参考折线的最近距离；先把参考折线按 5 mm 稠密化再建 KD 树。"""

    def __init__(self, ref_xy: np.ndarray, dense_step: float = 0.005):
        self.dense = resample_arclength(ref_xy, dense_step)
        self.tree = cKDTree(self.dense)

    def __call__(self, xy: np.ndarray) -> np.ndarray:
        dist, _ = self.tree.query(np.asarray(xy, dtype=float), k=1)
        return dist


# ---------------------------------------------------------------- 指标
def geometric_metrics(xy: np.ndarray, dense_step: float,
                      resample_step: float) -> Dict[str, float]:
    """长度 / 曲率变化总和 / 最大曲率 / C1 / C2（全部 0.01 m 稠密采样）。"""
    dense = resample_arclength(xy, dense_step)
    heading = point_headings(dense)
    curvature = menger_curvature(dense)
    d_theta = np.abs(wrap_angle(np.diff(heading)))
    d_kappa = np.abs(np.diff(curvature))
    return {
        "length_m": polyline_length(xy),
        "curvature_sum_rad": curvature_change_sum(xy, resample_step),
        "max_curvature_1_m": float(np.max(np.abs(curvature))),
        "c1_max_jump_deg": float(np.degrees(np.max(d_theta))) if len(d_theta) else 0.0,
        "c2_max_jump_1_m": float(np.max(d_kappa)) if len(d_kappa) else 0.0,
    }
