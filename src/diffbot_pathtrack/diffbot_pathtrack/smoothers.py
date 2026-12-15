"""两种平滑器：分段三次贝塞尔（角点切割）与三次 B 样条。

两者共享同一份输入（`SmoothingInput.nodes`，视线捷径角点）与同一套约束检查，
候选参数穷举后取“满足碰撞 / 曲率 / 偏离约束的最平滑解”，即最大曲率最小者。
碰撞判据使用与规划阶段一致的 0.15 m 膨胀栅格。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.interpolate import splev, splprep

from .geometry import (ObstacleField, Path, PolylineDistance,
                       geometric_metrics, polyline_length, resample_arclength)
from .interfaces import SmoothingConstraints, SmoothingInput, SmoothingOutput

EPS = 1e-9


@dataclass
class Candidate:
    xy: np.ndarray
    params: Dict[str, float]
    metrics: Dict[str, float]
    feasible: bool
    reasons: List[str]


def _visible(obstacle: ObstacleField, a: np.ndarray, b: np.ndarray,
             step: float) -> bool:
    length = float(np.hypot(*(b - a)))
    n = max(2, int(math.ceil(length / step)) + 1)
    t = np.linspace(0.0, 1.0, n)[:, None]
    return bool(np.all(obstacle.is_free(a[None, :] + t * (b - a)[None, :])))


def shortcut_nodes(raw_xy: np.ndarray, obstacle: ObstacleField, step: float,
                   min_node_spacing: float = 0.0) -> np.ndarray:
    """膨胀栅格上的贪心视线捷径，采样步长与评估口径一致（默认 0.01 m）。

    与 planner_bench 内置版本的区别：碰撞判定用更细的采样，避免弦线擦过
    膨胀障碍格角点却因 0.025 m 采样被漏检，保证交给平滑器的折线本身安全。
    min_node_spacing > 0 时会合并过近节点（合并后的弦若不可见则回退），
    避免 3~10 cm 的碎段把角点曲率推到不可行的量级。
    """
    pts = np.asarray(raw_xy, dtype=float)
    if len(pts) < 3:
        return pts.copy()

    def visible(a, b):
        return _visible(obstacle, a, b, step)

    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not visible(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    nodes = np.asarray(out, dtype=float)
    if min_node_spacing <= 0.0 or len(nodes) < 3:
        return nodes

    keep = [0]
    for k in range(1, len(nodes) - 1):
        if float(np.hypot(*(nodes[k] - nodes[keep[-1]]))) >= min_node_spacing:
            keep.append(k)
    keep.append(len(nodes) - 1)
    merged = [nodes[0]]
    for a, b in zip(keep[:-1], keep[1:]):
        if visible(nodes[a], nodes[b]):
            merged.append(nodes[b])
        else:                       # 合并后不可见：保留原始中间节点
            merged.extend(nodes[a + 1:b + 1])
    return np.asarray(merged, dtype=float)


def evaluate_path(dense_xy: np.ndarray, start: np.ndarray, goal: np.ndarray,
                  ref_distance: PolylineDistance, obstacle: ObstacleField,
                  constraints: SmoothingConstraints,
                  raw_distance: Optional[PolylineDistance] = None) -> Candidate:
    """对一个候选曲线计算全部约束指标并判定可行性。

    `ref_distance` 是平滑器自身的输入折线（约束“偏离程度”用），
    `raw_distance` 是 planner_bench 的原始栅格路径（仅用于报告全链路偏离）。
    """
    dense = resample_arclength(dense_xy, constraints.dense_step)
    geom = geometric_metrics(dense, constraints.dense_step,
                             constraints.resample_step)
    dev = ref_distance(dense)
    clear_inf, clear_raw = obstacle.clearance(dense)
    metrics = {
        **geom,
        "deviation_mean_m": float(np.mean(dev)),
        "deviation_max_m": float(np.max(dev)),
        "deviation_raw_max_m": (float(np.max(raw_distance(dense)))
                                if raw_distance is not None else 0.0),
        "min_clearance_inflated_m": float(np.min(clear_inf)),
        "min_clearance_raw_m": float(np.min(clear_raw)),
        "endpoint_error_m": float(max(
            np.hypot(*(dense[0] - start)), np.hypot(*(dense[-1] - goal)))),
        "collision_free": bool(np.all(obstacle.is_free(dense))),
        "n_samples": int(len(dense)),
    }
    ok, reasons = constraints.check(metrics)
    return Candidate(xy=dense, params={}, metrics=metrics,
                     feasible=ok, reasons=reasons)


def _pick(cands: Sequence[Candidate]) -> Candidate:
    """优先取可行解中最大曲率最小者；全不可行时取违规最少、曲率最小者。"""
    feasible = [c for c in cands if c.feasible]
    if feasible:
        return min(feasible, key=lambda c: c.metrics["max_curvature_1_m"])
    return min(cands, key=lambda c: (
        len(c.reasons), c.metrics["max_curvature_1_m"]))


# ---------------------------------------------------------------- 贝塞尔
class BezierSmoother:
    """分段三次贝塞尔：在每个角点两侧各切 d，控制点取 (A, P, P, B)。

    P1 = P2 = 角点等价于二次贝塞尔的升阶形式，因此与前后直线段 G1 连续；
    d = ratio * min(|P_prev P|, |P P_next|)，ratio 越大越平滑、偏离越大。
    由于直线段曲率为 0 而贝塞尔端点曲率非 0，接缝处只有 C1、不保证 C2。
    """

    name = "bezier"

    def __init__(self, constraints: SmoothingConstraints,
                 obstacle: ObstacleField):
        self.cfg = constraints
        self.obstacle = obstacle

    @staticmethod
    def _sample_cubic(p0, p1, p2, p3, step: float) -> np.ndarray:
        length = (np.hypot(*(p1 - p0)) + np.hypot(*(p2 - p1)) +
                  np.hypot(*(p3 - p2)))
        n = max(8, int(math.ceil(length / step)) + 1)
        t = np.linspace(0.0, 1.0, n)[:, None]
        mt = 1.0 - t
        return (mt ** 3) * p0 + 3 * (mt ** 2) * t * p1 + \
            3 * mt * (t ** 2) * p2 + (t ** 3) * p3

    def _build(self, nodes: np.ndarray, ratio: float) -> np.ndarray:
        pieces: List[np.ndarray] = []
        cursor = nodes[0]
        for i in range(1, len(nodes) - 1):
            a, p, b = nodes[i - 1], nodes[i], nodes[i + 1]
            len_in = float(np.hypot(*(p - a)))
            len_out = float(np.hypot(*(b - p)))
            if len_in < EPS or len_out < EPS:
                continue
            d = ratio * min(len_in, len_out)
            u_in = (p - a) / len_in
            u_out = (b - p) / len_out
            cut_a = p - d * u_in
            cut_b = p + d * u_out
            if np.hypot(*(cut_a - cursor)) > EPS:
                pieces.append(np.vstack((cursor, cut_a)))
            pieces.append(self._sample_cubic(cut_a, p, p, cut_b,
                                             self.cfg.dense_step))
            cursor = cut_b
        if np.hypot(*(nodes[-1] - cursor)) > EPS:
            pieces.append(np.vstack((cursor, nodes[-1])))
        if not pieces:
            return nodes.copy()
        return np.vstack(pieces)

    def smooth(self, data: SmoothingInput) -> SmoothingOutput:
        nodes = np.asarray(data.nodes, dtype=float)
        ref_distance = PolylineDistance(nodes)
        raw_distance = PolylineDistance(data.raw_points)
        cands: List[Candidate] = []
        for ratio in self.cfg.bezier_cut_ratios:   # 由大到小，优先最平滑
            cand = evaluate_path(self._build(nodes, ratio), data.start, data.goal,
                                 ref_distance, self.obstacle, self.cfg,
                                 raw_distance)
            cand.params = {"cut_ratio": float(ratio)}
            cands.append(cand)
            if cand.feasible:
                break
        best = _pick(cands)
        return SmoothingOutput(
            method=self.name,
            path=Path(best.xy, source="%s:%s" % (data.planner, data.scenario_id)),
            control_points=nodes,
            feasible=best.feasible,
            params=best.params,
            message="; ".join(best.reasons),
        )


# ---------------------------------------------------------------- B 样条
class BSplineSmoother:
    """三次 B 样条（scipy splprep），端点用大权重锚定。

    三次样条在节点处 C2 连续；平滑因子 s = n * delta^2 对应逐点残差容忍 delta，
    delta 越大曲线越平滑、越贴近“弦”而偏离原始折线，因此用同样的候选搜索取
    “满足全部约束且最大曲率最小”的解。
    """

    name = "bspline"

    def __init__(self, constraints: SmoothingConstraints,
                 obstacle: ObstacleField):
        self.cfg = constraints
        self.obstacle = obstacle

    def _controls(self, nodes: np.ndarray) -> np.ndarray:
        """按固定间距沿折线加密控制点（保留全部角点），避免长短段悬殊导致过冲。"""
        step = self.cfg.bspline_control_step
        out = [nodes[0]]
        for a, b in zip(nodes[:-1], nodes[1:]):
            length = float(np.hypot(*(b - a)))
            n = max(1, int(round(length / step)))
            for k in range(1, n + 1):
                out.append(a + (k / n) * (b - a))
        return np.asarray(out, dtype=float)

    def _fit(self, nodes: np.ndarray, delta: float) -> Tuple[np.ndarray, dict]:
        ctrl = self._controls(nodes)
        n = len(ctrl)
        k = min(3, n - 1)
        w = np.ones(n)
        w[0] = w[-1] = self.cfg.bspline_endpoint_weight
        tck, _ = splprep([ctrl[:, 0], ctrl[:, 1]],
                         s=delta ** 2 * n, k=k, w=w)
        uu = np.linspace(0.0, 1.0, 5000)
        x, y = splev(uu, tck)
        return np.column_stack((x, y)), {
            "k": float(k), "s": float(delta ** 2 * n), "n_ctrl": float(n)}

    def smooth(self, data: SmoothingInput) -> SmoothingOutput:
        nodes = np.asarray(data.nodes, dtype=float)
        ref_distance = PolylineDistance(nodes)
        raw_distance = PolylineDistance(data.raw_points)
        if len(nodes) < 3:
            dense = nodes.copy()
            cand = evaluate_path(dense, data.start, data.goal, ref_distance,
                                 self.obstacle, self.cfg, raw_distance)
            cand.params = {"k": 0.0, "delta": 0.0}
            return SmoothingOutput(self.name, Path(cand.xy),
                                   control_points=nodes,
                                   feasible=cand.feasible,
                                   params=cand.params,
                                   message="; ".join(cand.reasons))
        cands: List[Candidate] = []
        for delta in self.cfg.bspline_deviation_candidates:
            xy, extra = self._fit(nodes, delta)
            cand = evaluate_path(xy, data.start, data.goal, ref_distance,
                                 self.obstacle, self.cfg, raw_distance)
            cand.params = {**extra, "delta": float(delta)}
            cands.append(cand)
        best = _pick(cands)
        return SmoothingOutput(
            method=self.name,
            path=Path(best.xy, source="%s:%s" % (data.planner, data.scenario_id)),
            control_points=nodes,
            feasible=best.feasible,
            params=best.params,
            message="; ".join(best.reasons),
        )


def make_smoothers(cfg: SmoothingConstraints, obstacle: ObstacleField):
    return [BezierSmoother(cfg, obstacle), BSplineSmoother(cfg, obstacle)]
