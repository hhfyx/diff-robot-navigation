"""冻结接口（INTERFACE.md v1）的 Python 定义。

下游（平滑器、跟踪器、评估脚本）只依赖本文件中的数据结构与 Protocol，
不允许在别处重新定义输入/输出字段。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Protocol, Tuple

import numpy as np

from .geometry import Path


# ---------------------------------------------------------------- 约束
@dataclass(frozen=True)
class VehicleLimits:
    wheel_separation: float
    wheel_radius: float
    footprint: Tuple[float, float]
    max_speed: float
    max_accel: float
    max_decel: float
    max_yaw_rate: float
    max_lateral_accel: float

    @property
    def max_curvature(self) -> float:
        """运动学允许的最大曲率（1/m），由最大偏航角速度与巡航速度推得。"""
        return self.max_yaw_rate / max(self.max_speed, 1e-6)


@dataclass(frozen=True)
class SmoothingConstraints:
    max_curvature: float
    min_turning_radius: float
    max_deviation: float
    resample_step: float
    dense_step: float
    bezier_cut_ratios: Tuple[float, ...]
    bspline_deviation_candidates: Tuple[float, ...]
    min_node_spacing: float
    bspline_control_step: float
    bspline_endpoint_weight: float

    def check(self, metrics: Dict[str, float]) -> Tuple[bool, List[str]]:
        """按 INTERFACE.md §6.1 判定可行解，返回 (是否可行, 违规原因)。"""
        reasons = []
        if metrics["max_curvature_1_m"] > self.max_curvature + 1e-6:
            reasons.append("max_curvature %.3f > %.3f 1/m"
                           % (metrics["max_curvature_1_m"], self.max_curvature))
        if metrics["deviation_max_m"] > self.max_deviation + 1e-6:
            reasons.append("deviation %.3f > %.3f m"
                           % (metrics["deviation_max_m"], self.max_deviation))
        if not metrics["collision_free"]:
            reasons.append("collision")
        return (len(reasons) == 0), reasons


@dataclass(frozen=True)
class TrackerParams:
    dt: float
    lookahead_base: float
    lookahead_gain: float
    lookahead_min: float
    lookahead_max: float
    curvature_gain: float
    goal_tolerance: float
    time_limit: float
    tau_v: float
    tau_w: float
    lateral_offsets: Tuple[float, ...]


@dataclass(frozen=True)
class Config:
    vehicle: VehicleLimits
    smoothing: SmoothingConstraints
    tracker: TrackerParams
    raw: dict = field(default_factory=dict, repr=False)

    @classmethod
    def from_dict(cls, d: dict) -> "Config":
        v = d["vehicle"]
        s = d["smoothing"]
        t = d["tracking"]
        return cls(
            vehicle=VehicleLimits(
                wheel_separation=float(v["wheel_separation"]),
                wheel_radius=float(v["wheel_radius"]),
                footprint=tuple(float(x) for x in v["footprint"]),
                max_speed=float(v["max_speed"]),
                max_accel=float(v["max_accel"]),
                max_decel=float(v["max_decel"]),
                max_yaw_rate=float(v["max_yaw_rate"]),
                max_lateral_accel=float(v["max_lateral_accel"]),
            ),
            smoothing=SmoothingConstraints(
                max_curvature=float(s["max_curvature"]),
                min_turning_radius=float(s["min_turning_radius"]),
                max_deviation=float(s["max_deviation"]),
                resample_step=float(s["resample_step"]),
                dense_step=float(s["dense_step"]),
                bezier_cut_ratios=tuple(float(x) for x in s["bezier_cut_ratios"]),
                bspline_deviation_candidates=tuple(
                    float(x) for x in s["bspline_deviation_candidates"]),
                min_node_spacing=float(s["min_node_spacing"]),
                bspline_control_step=float(s["bspline_control_step"]),
                bspline_endpoint_weight=float(s["bspline_endpoint_weight"]),
            ),
            tracker=TrackerParams(
                dt=float(t["dt"]),
                lookahead_base=float(t["lookahead_base"]),
                lookahead_gain=float(t["lookahead_gain"]),
                lookahead_min=float(t["lookahead_min"]),
                lookahead_max=float(t["lookahead_max"]),
                curvature_gain=float(t["curvature_gain"]),
                goal_tolerance=float(t["goal_tolerance"]),
                time_limit=float(t["time_limit"]),
                tau_v=float(t["tau_v"]),
                tau_w=float(t["tau_w"]),
                lateral_offsets=tuple(float(x) for x in t["lateral_offsets"]),
            ),
            raw=d,
        )


# ---------------------------------------------------------------- 平滑 I/O
@dataclass
class SmoothingInput:
    scenario_id: str
    planner: str
    map_yaml: str
    raw_points: np.ndarray          # planner_bench 的 raw_path（M,2）
    nodes: np.ndarray               # 共享预处理：视线捷径角点（K,2）
    start: np.ndarray               # (2,)
    goal: np.ndarray                # (2,)


@dataclass
class SmoothingOutput:
    method: str
    path: Path
    control_points: np.ndarray
    feasible: bool
    params: Dict[str, float] = field(default_factory=dict)
    message: str = ""


class PathSmoother(Protocol):
    name: str

    def smooth(self, data: SmoothingInput) -> SmoothingOutput: ...


# ---------------------------------------------------------------- 跟踪 I/O
@dataclass
class TrackingInput:
    reference: Path
    initial_pose: np.ndarray        # [x, y, theta]
    label: str
    offset: float


@dataclass
class TrackingOutput:
    label: str
    offset: float
    success: bool
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    theta: np.ndarray
    v: np.ndarray
    omega: np.ndarray
    lookahead: np.ndarray
    e_y: np.ndarray
    e_theta: np.ndarray
    stats: Dict[str, float]


class Tracker(Protocol):
    name: str

    def track(self, data: TrackingInput) -> TrackingOutput: ...
