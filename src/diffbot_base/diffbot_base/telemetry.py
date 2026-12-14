#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""协议解析与差速里程计积分（纯 Python，方便脱离 ROS 单测）。

协议来源：仓库 firmware/Inc/protocol.h
    上位机 -> 下位机（115200 8N1，一行一条，\\r\\n 结尾）
        V <v> <w>      线速度 m/s + 角速度 rad/s（w 正 = 逆时针/左转）
        S              立即停车
        Z              编码器清零
        P <kp> <ki> <kd>
        R              恢复默认
        ?              查询参数
    下位机 -> 上位机（50 Hz）
        T,<ms>,<vL>,<vR>,<tgtL>,<tgtR>,<tickL>,<tickR>,<dutyL>,<dutyR>,<lost>

方向约定（重要）：
    固件的 V 指令接收的是“车体”线速度/角速度，左右轮解算在固件内部完成，
    因此本节点不对 cmd_vel 做单轮取反。
    本节点只在“读数侧”提供 left_tick_sign / right_tick_sign：
      实车若前进时右轮 tick 减小（编码器相序/接线导致），把 right_tick_sign 设为 -1，
      里程计与关节状态即恢复为“前进为正”。不要改固件或 URDF 来抵消这个符号。
"""

import math
from dataclasses import dataclass
from typing import Optional

TELEMETRY_FIELD_COUNT = 11  # 'T' + 10 个字段


@dataclass
class Telemetry:
    """一帧 T 遥测。"""

    ms: int
    v_left: float
    v_right: float
    target_left: float
    target_right: float
    ticks_left: int
    ticks_right: int
    duty_left: int
    duty_right: int
    lost: int


@dataclass
class OdomStep:
    """一次遥测增量对应的轮子/车体运动。"""

    d_left_m: float
    d_right_m: float
    ds_m: float
    dyaw_rad: float
    v_mps: float
    w_radps: float
    dt_s: float


def parse_telemetry(line: str) -> Optional[Telemetry]:
    """解析一行；不是合法 T 帧返回 None（启动横幅、OK、噪声行都会被忽略）。"""
    if not line:
        return None
    line = line.strip()
    if not line.startswith("T,"):
        return None

    parts = line.split(",")
    if len(parts) != TELEMETRY_FIELD_COUNT:
        return None

    try:
        return Telemetry(
            ms=int(float(parts[1])),
            v_left=float(parts[2]),
            v_right=float(parts[3]),
            target_left=float(parts[4]),
            target_right=float(parts[5]),
            ticks_left=int(float(parts[6])),
            ticks_right=int(float(parts[7])),
            duty_left=int(float(parts[8])),
            duty_right=int(float(parts[9])),
            lost=int(float(parts[10])),
        )
    except (ValueError, IndexError):
        return None


def int32_delta(now: int, prev: int) -> int:
    """固件累计 tick 是 int32，按 2^32 回绕计算有符号增量。"""
    d = (int(now) - int(prev)) & 0xFFFFFFFF
    if d >= 0x80000000:
        d -= 0x100000000
    return d


class DifferentialOdometry:
    """用 tick 差分积分二维位姿。

    只依赖标定参数，不依赖固件上报的 vL/vR（固件那组速度用的是它自己的
    board.h 常数，未标定前不可信）。所有参数都应来自 YAML。
    """

    def __init__(
        self,
        wheel_separation: float,
        wheel_radius: float,
        counts_per_rev: float,
        left_tick_sign: float = 1.0,
        right_tick_sign: float = 1.0,
    ):
        if wheel_separation <= 0.0:
            raise ValueError("wheel_separation 必须 > 0")
        if wheel_radius <= 0.0:
            raise ValueError("wheel_radius 必须 > 0")
        if counts_per_rev <= 0.0:
            raise ValueError("counts_per_rev 必须 > 0")

        self.wheel_separation = float(wheel_separation)
        self.wheel_radius = float(wheel_radius)
        self.counts_per_rev = float(counts_per_rev)
        self.left_tick_sign = float(left_tick_sign)
        self.right_tick_sign = float(right_tick_sign)

        self.meters_per_count = 2.0 * math.pi * self.wheel_radius / self.counts_per_rev
        self.rad_per_count = 2.0 * math.pi / self.counts_per_rev

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._prev_ticks_l: Optional[int] = None
        self._prev_ticks_r: Optional[int] = None

    def reset(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._prev_ticks_l = None
        self._prev_ticks_r = None

    @property
    def initialized(self) -> bool:
        return self._prev_ticks_l is not None

    def update(self, ticks_left: int, ticks_right: int, dt_s: float) -> OdomStep:
        """输入绝对 tick 与帧间隔，返回本帧增量并更新内部位姿。"""
        if self._prev_ticks_l is None:
            self._prev_ticks_l = int(ticks_left)
            self._prev_ticks_r = int(ticks_right)
            return OdomStep(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        d_l_counts = int32_delta(ticks_left, self._prev_ticks_l)
        d_r_counts = int32_delta(ticks_right, self._prev_ticks_r)
        self._prev_ticks_l = int(ticks_left)
        self._prev_ticks_r = int(ticks_right)

        d_left = d_l_counts * self.meters_per_count * self.left_tick_sign
        d_right = d_r_counts * self.meters_per_count * self.right_tick_sign

        ds = 0.5 * (d_left + d_right)
        dyaw = (d_right - d_left) / self.wheel_separation

        # 中点积分：直线/纯旋转之外比欧拉积分更稳
        self.x += ds * math.cos(self.yaw + 0.5 * dyaw)
        self.y += ds * math.sin(self.yaw + 0.5 * dyaw)
        self.yaw += dyaw

        dt = float(dt_s) if dt_s and dt_s > 0.0 else 0.0
        v = ds / dt if dt > 0.0 else 0.0
        w = dyaw / dt if dt > 0.0 else 0.0

        return OdomStep(d_left, d_right, ds, dyaw, v, w, dt)

    def wheel_position_rad(self, ticks: int, side: str) -> float:
        sign = self.left_tick_sign if side == "left" else self.right_tick_sign
        return int(ticks) * self.rad_per_count * sign
