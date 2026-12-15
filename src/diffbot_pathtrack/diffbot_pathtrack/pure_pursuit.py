"""自适应前视纯跟踪（pure pursuit）与差速底盘离线仿真。

控制律：
    alpha = atan2(y_t - y, x_t - x) - theta
    kappa = 2 sin(alpha) / Ld                      （纯跟踪几何）
    omega = v * kappa                              （差速运动学）
    Ld    = clip(base + gain * v, Ld_min, Ld_max) / (1 + k_curv * |kappa|)

速度规划：同时受巡航上限、横向加速度上限（弯道限速）与终点制动距离约束，
再经加速度限幅与执行器一阶滞后，得到实际 v / omega。

仿真是理想定位、无噪声的确定性模型：初始位姿偏差由调用方给定，
用于产生可观测、可复现的横向误差，而不是掩盖控制器行为。
"""

from __future__ import annotations

import math
from typing import Dict, List

import numpy as np

from .geometry import Path, wrap_angle
from .interfaces import TrackerParams, TrackingInput, TrackingOutput, VehicleLimits


class PurePursuitTracker:
    name = "pure_pursuit"

    def __init__(self, params: TrackerParams, limits: VehicleLimits,
                 max_curvature: float):
        self.p = params
        self.lim = limits
        self.kappa_max = max_curvature

    def track(self, data: TrackingInput) -> TrackingOutput:
        ref: Path = data.reference
        if ref.s is None or ref.heading is None or ref.curvature is None:
            raise RuntimeError("参考路径缺少几何信息，请先调用 Path.with_geometry()")

        p, lim = self.p, self.lim
        dt = p.dt
        max_steps = int(p.time_limit / dt)

        x, y, theta = (float(v) for v in data.initial_pose)
        v = 0.0
        omega = 0.0

        idx = int(np.argmin(np.hypot(ref.xy[:, 0] - x, ref.xy[:, 1] - y)))

        t_hist: List[float] = []
        x_hist: List[float] = []
        y_hist: List[float] = []
        th_hist: List[float] = []
        v_hist: List[float] = []
        w_hist: List[float] = []
        ld_hist: List[float] = []
        ey_hist: List[float] = []
        eth_hist: List[float] = []
        idx_hist: List[int] = []
        travel = 0.0
        success = False
        last_progress_s = 0.0
        last_progress_t = 0.0
        stall_window = 5.0

        for step in range(max_steps):
            # ---- 最近点投影（单调前向窗口，避免整条路径重复搜索）
            lo = max(0, idx - 10)
            hi = min(ref.n, idx + 400)
            d = np.hypot(ref.xy[lo:hi, 0] - x, ref.xy[lo:hi, 1] - y)
            idx = lo + int(np.argmin(d))

            remaining = float(ref.s[-1] - ref.s[idx])
            kappa_ref = abs(float(ref.curvature[idx]))

            # ---- 自适应前视：随速度增大、随曲率收紧
            ld = p.lookahead_base + p.lookahead_gain * v
            ld = min(max(ld, p.lookahead_min), p.lookahead_max)
            ld = ld / (1.0 + p.curvature_gain * kappa_ref)
            ld = min(max(ld, 0.5 * p.lookahead_min), p.lookahead_max)

            j = min(ref.n - 1, int(np.searchsorted(ref.s, ref.s[idx] + ld)))
            tx, ty = float(ref.xy[j, 0]), float(ref.xy[j, 1])
            delta = math.hypot(tx - x, ty - y)

            if delta < 1e-3:
                alpha = 0.0
                dist = max(delta, 0.05)
            else:
                alpha = float(wrap_angle(math.atan2(ty - y, tx - x) - theta))
                dist = delta

            kappa_cmd = 2.0 * math.sin(alpha) / dist
            kappa_app = min(max(kappa_cmd, -self.kappa_max), self.kappa_max)
            omega_cmd = min(max(v * kappa_app, -lim.max_yaw_rate),
                            lim.max_yaw_rate)

            # ---- 速度规划：巡航 / 弯道 / 终点制动三者取小
            v_curve = math.sqrt(lim.max_lateral_accel /
                                max(abs(kappa_app), 1e-3))
            # 制动曲线留 3 cm 余量，抵消 50 Hz 离散化与执行器滞后
            v_stop = math.sqrt(2.0 * lim.max_decel *
                               max(remaining - 0.03, 0.0))
            v_target = min(lim.max_speed, v_curve, v_stop)
            # 末段蠕行：制动曲线在最后几厘米退化为爬行，给下限避免提前停住
            if remaining <= 0.35 * p.goal_tolerance:
                v_target = 0.0
            elif remaining < 0.25:
                v_target = min(v_target, 0.04)

            # ---- 执行器一阶滞后 + 加速度限幅（限幅作用在实际速度上）
            v_resp = v + (v_target - v) * (1.0 - math.exp(-dt / p.tau_v))
            v_new = v + min(max(v_resp - v, -lim.max_decel * dt),
                            lim.max_accel * dt)
            w_new = omega + (omega_cmd - omega) * (1.0 - math.exp(-dt / p.tau_w))

            # ---- 差速运动学积分（中点法）
            th_mid = theta + 0.5 * w_new * dt
            x += v_new * dt * math.cos(th_mid)
            y += v_new * dt * math.sin(th_mid)
            theta = float(wrap_angle(theta + w_new * dt))
            travel += v_new * dt
            v, omega = v_new, w_new

            # ---- 最近点误差（记录用）
            lo2 = max(0, idx - 10)
            hi2 = min(ref.n, idx + 60)
            d2 = np.hypot(ref.xy[lo2:hi2, 0] - x, ref.xy[lo2:hi2, 1] - y)
            k = lo2 + int(np.argmin(d2))
            idx = k
            nx, ny = float(ref.xy[k, 0]), float(ref.xy[k, 1])
            h = float(ref.heading[k])
            e_y = -math.sin(h) * (x - nx) + math.cos(h) * (y - ny)
            e_th = float(wrap_angle(theta - h))

            t_hist.append(step * dt)
            x_hist.append(x)
            y_hist.append(y)
            th_hist.append(theta)
            v_hist.append(v)
            w_hist.append(omega)
            ld_hist.append(ld)
            ey_hist.append(e_y)
            eth_hist.append(e_th)
            idx_hist.append(k)

            goal_err = math.hypot(x - ref.xy[-1, 0], y - ref.xy[-1, 1])
            # 停稳在终点附近即判定结束，成功与否以停车位置误差为准
            if v < 0.02 and remaining < 0.35:
                success = goal_err <= p.goal_tolerance
                break

            # ---- 卡死保护：5 s 内沿路径前进不足 5 cm 视为失败，避免跑满时间上限
            if ref.s[idx] > last_progress_s + 0.05:
                last_progress_s = float(ref.s[idx])
                last_progress_t = step * dt
            elif step * dt - last_progress_t > stall_window:
                break

        stats = self._stats(np.asarray(ey_hist), np.asarray(eth_hist),
                            np.asarray(v_hist), np.asarray(ld_hist),
                            np.asarray(idx_hist), ref, travel,
                            float(t_hist[-1]) if t_hist else 0.0,
                            (x, y, theta), success)
        return TrackingOutput(
            label=data.label, offset=float(data.offset), success=success,
            t=np.asarray(t_hist), x=np.asarray(x_hist), y=np.asarray(y_hist),
            theta=np.asarray(th_hist), v=np.asarray(v_hist),
            omega=np.asarray(w_hist), lookahead=np.asarray(ld_hist),
            e_y=np.asarray(ey_hist), e_theta=np.asarray(eth_hist), stats=stats,
        )

    @staticmethod
    def _stats(e_y: np.ndarray, e_th: np.ndarray, v: np.ndarray,
               ld: np.ndarray, idx: np.ndarray, ref: Path, travel: float,
               time_s: float, final_pose, success: bool) -> Dict[str, float]:
        if len(e_y) == 0:
            return {}
        kappa_ref = np.abs(ref.curvature[idx])
        # 稳态统计：排除起步 1.0 m 的收敛段，避免初始横向偏移污染硬指标
        settled = ref.s[idx] > 1.0
        straight = (kappa_ref < 0.1) & settled
        out = {
            "success": float(success),
            "time_s": time_s,
            "travel_m": travel,
            "e_y_rms_m": float(np.sqrt(np.mean(e_y ** 2))),
            "e_y_max_m": float(np.max(np.abs(e_y))),
            "straight_e_y_rms_m": (float(np.sqrt(np.mean(e_y[straight] ** 2)))
                                   if np.any(straight) else 0.0),
            "straight_e_y_max_m": (float(np.max(np.abs(e_y[straight])))
                                   if np.any(straight) else 0.0),
            "straight_ratio": float(np.mean(straight)),
            "e_theta_rms_deg": float(np.degrees(np.sqrt(np.mean(e_th ** 2)))),
            "e_theta_max_deg": float(np.degrees(np.max(np.abs(e_th)))),
            "v_mean_m_s": float(np.mean(v)),
            "v_max_m_s": float(np.max(v)),
            "lookahead_mean_m": float(np.mean(ld)),
            "final_pos_err_m": float(math.hypot(final_pose[0] - ref.xy[-1, 0],
                                                final_pose[1] - ref.xy[-1, 1])),
            "final_heading_err_deg": float(np.degrees(abs(wrap_angle(
                final_pose[2] - float(ref.heading[-1]))))),
        }
        return out
