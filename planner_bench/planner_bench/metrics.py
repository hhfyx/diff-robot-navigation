"""路径几何指标：长度、重采样、捷径平滑、曲率变化总和。

为保证三种算法可比，所有算法输出的原始折线都会经过同一套后处理：
  1) 贪心视线捷径（在膨胀栅格上做线段碰撞检查，保留安全余量）；
  2) Chaikin 角点切割（2 次），若平滑后出现穿障则回退到捷径结果；
  3) 按固定弧长重采样，再据此计算曲率变化总和 Σ|Δθ|。
"""

from __future__ import annotations

import math
from typing import Callable, List, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


def polyline_length(points: Sequence[Point]) -> float:
    if len(points) < 2:
        return 0.0
    p = np.asarray(points, dtype=float)
    return float(np.sum(np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1]))))


def resample_path(points: Sequence[Point], step: float = 0.05) -> List[Point]:
    """按固定弧长 step 对折线重采样。"""
    if len(points) < 2:
        return [tuple(points[0])] if points else []
    p = np.asarray(points, dtype=float)
    seg = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1]))
    cum = np.concatenate(([0.0], np.cumsum(seg)))
    total = float(cum[-1])
    if total < 1e-9:
        return [tuple(p[0])]
    n = max(2, int(math.ceil(total / step)) + 1)
    s = np.linspace(0.0, total, n)
    x = np.interp(s, cum, p[:, 0])
    y = np.interp(s, cum, p[:, 1])
    out = np.column_stack((x, y))
    return [tuple(map(float, pt)) for pt in out]


def shortcut_path(points: Sequence[Point],
                  segment_free: Callable[[Point, Point], bool]) -> List[Point]:
    """贪心视线捷径：每步直接连到最远的可见点。"""
    if len(points) < 3:
        return [tuple(p) for p in points]
    pts = [tuple(map(float, p)) for p in points]
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not segment_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def chaikin(points: Sequence[Point], iterations: int = 2) -> List[Point]:
    """Chaikin 角点切割，端点保持不动。"""
    pts = [tuple(map(float, p)) for p in points]
    for _ in range(iterations):
        if len(pts) < 3:
            break
        new_pts = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            q = (0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1])
            r = (0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1])
            new_pts.extend((q, r))
        new_pts.append(pts[-1])
        pts = new_pts
    return pts


def _path_free(points: Sequence[Point],
               segment_free: Callable[[Point, Point], bool]) -> bool:
    return all(segment_free(points[i], points[i + 1])
               for i in range(len(points) - 1))


def smooth_path(points: Sequence[Point],
                segment_free: Callable[[Point, Point], bool],
                iterations: int = 2) -> List[Point]:
    """统一的路径后处理：捷径 + Chaikin（带碰撞回退）。"""
    sc = shortcut_path(points, segment_free)
    sm = chaikin(sc, iterations=iterations)
    if _path_free(sm, segment_free):
        return sm
    return sc


def curvature_change_sum(points: Sequence[Point], step: float = 0.05) -> float:
    """按固定弧长重采样后，累计相邻航向角之差的绝对值（弧度）。"""
    rs = resample_path(points, step=step)
    if len(rs) < 3:
        return 0.0
    p = np.asarray(rs, dtype=float)
    d = np.diff(p, axis=0)
    headings = np.arctan2(d[:, 1], d[:, 0])
    diffs = np.diff(headings)
    diffs = (diffs + np.pi) % (2.0 * np.pi) - np.pi
    return float(np.sum(np.abs(diffs)))
