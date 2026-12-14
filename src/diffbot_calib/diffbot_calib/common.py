#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""标定脚本公共工具：odom 订阅、20 Hz 速度下发、直线/旋转闭环、CSV 输出。

所有标定脚本的约定：
  * 话题：/cmd_vel（发布）、/wheel/odom（订阅）、/imu/data（IMU）。
  * 没有话题/没有数据时，wait_* 会在超时后返回 False，脚本以退出码 2 结束。
  * 默认输出目录：/home/hhf/bishe/2026-12-14/calib_outputs
    （可用 --out-dir 或环境变量 CALIB_OUT_DIR 覆盖）。
"""

import csv
import json
import math
import os
import threading
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

DEFAULT_OUT_DIR = os.environ.get(
    "CALIB_OUT_DIR", "/home/hhf/bishe/2026-12-14/calib_outputs"
)


def yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomBuffer:
    """线程安全地保存最新一帧 /wheel/odom。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._pose = None
        self._wall = 0.0
        self.count = 0

    def callback(self, msg: Odometry) -> None:
        pose = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            yaw_from_quaternion(msg.pose.pose.orientation),
        )
        with self._lock:
            self._pose = pose
            self._wall = time.monotonic()
            self.count += 1

    def pose(self):
        with self._lock:
            return self._pose

    def age(self) -> float:
        with self._lock:
            if self._pose is None:
                return float("inf")
            return time.monotonic() - self._wall


class Motion:
    """20 Hz 持续发布 /cmd_vel。"""

    def __init__(self, node, topic: str = "/cmd_vel"):
        self.node = node
        self.pub = node.create_publisher(Twist, topic, 10)
        self.period = 0.05

    def send(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub.publish(msg)

    def stop(self) -> None:
        self.send(0.0, 0.0)


def spin_for(node, seconds: float, motion: Motion = None, v: float = 0.0,
             w: float = 0.0) -> None:
    """按 20 Hz 持续下发速度并 spin，用于启动/停止过渡。"""
    t0 = time.monotonic()
    next_pub = t0
    while time.monotonic() - t0 < seconds:
        now = time.monotonic()
        if motion is not None and now >= next_pub:
            motion.send(v, w)
            next_pub += 0.05
        rclpy.spin_once(node, timeout_sec=0.005)


def wait_for_topic(node, topic: str, timeout: float) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        names = [name for name, _ in node.get_topic_names_and_types()]
        if topic in names:
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return False


def require_topics(node, topics, timeout: float) -> bool:
    missing = []
    for topic in topics:
        if not wait_for_topic(node, topic, timeout):
            missing.append(topic)
    if missing:
        print(
            "[错误] 等待超时，未发现话题：%s。请确认实车驱动已启动、"
            "ROS_DOMAIN_ID 正确；脚本不会继续空等。" % ", ".join(missing)
        )
        return False
    return True


def wait_for_odom(node, buf: OdomBuffer, timeout: float, max_age: float = 1.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if buf.pose() is not None and buf.age() < max_age:
            return True
    return False


def drive_distance(node, motion: Motion, buf: OdomBuffer, distance: float,
                   speed: float, timeout: float):
    """沿起始航向闭环前进/后退 distance 米（按 odom 判断到达）。"""
    start = buf.pose()
    if start is None:
        return None

    x0, y0, yaw0 = start
    sign = 1.0 if distance >= 0.0 else -1.0
    target = abs(distance)
    cos_h, sin_h = math.cos(yaw0), math.sin(yaw0)

    t0 = time.monotonic()
    next_pub = t0
    timed_out = False
    while time.monotonic() - t0 < timeout:
        pose = buf.pose()
        if pose is not None:
            progress = sign * ((pose[0] - x0) * cos_h + (pose[1] - y0) * sin_h)
            if progress >= target:
                break
        now = time.monotonic()
        if now >= next_pub:
            motion.send(sign * speed, 0.0)
            next_pub += 0.05
        rclpy.spin_once(node, timeout_sec=0.005)
    else:
        timed_out = True

    motion.stop()
    spin_for(node, 0.4)
    end = buf.pose()
    if end is None:
        return None

    odom_distance = sign * ((end[0] - x0) * cos_h + (end[1] - y0) * sin_h)
    return {
        "odom_distance": odom_distance,
        "duration": time.monotonic() - t0,
        "timed_out": timed_out,
        "start": start,
        "end": end,
    }


def rotate_angle(node, motion: Motion, buf: OdomBuffer, angle: float,
                 w: float, timeout: float):
    """原地闭环旋转 angle 弧度（正=逆时针），用累积 yaw 判断到达。"""
    start = buf.pose()
    if start is None:
        return None

    yaw0 = start[2]
    sign = 1.0 if angle >= 0.0 else -1.0
    target = abs(angle)

    accumulated = 0.0
    last_yaw = yaw0
    t0 = time.monotonic()
    next_pub = t0
    timed_out = False
    while time.monotonic() - t0 < timeout:
        pose = buf.pose()
        if pose is not None:
            accumulated += wrap_angle(pose[2] - last_yaw)
            last_yaw = pose[2]
            if abs(accumulated) >= target:
                break
        now = time.monotonic()
        if now >= next_pub:
            motion.send(0.0, sign * w)
            next_pub += 0.05
        rclpy.spin_once(node, timeout_sec=0.005)
    else:
        timed_out = True

    motion.stop()
    spin_for(node, 0.4)
    end = buf.pose()

    return {
        "odom_angle": accumulated,
        "duration": time.monotonic() - t0,
        "timed_out": timed_out,
        "start": start,
        "end": end,
    }


def prompt_float(text: str, default=None):
    """交互输入一个浮点数；直接回车返回 default。"""
    while True:
        try:
            raw = input(text).strip()
        except EOFError:
            return default
        if not raw:
            return default
        try:
            return float(raw)
        except ValueError:
            print("  输入不是数字，请重试。")


def stats(values):
    if not values:
        return None
    n = len(values)
    mean = sum(values) / n
    if n > 1:
        var = sum((v - mean) ** 2 for v in values) / (n - 1)
        std = math.sqrt(var)
    else:
        std = 0.0
    return {
        "count": n,
        "mean": mean,
        "std": std,
        "min": min(values),
        "max": max(values),
    }


def make_out_dir(root: str, prefix: str) -> str:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(root, "%s_%s" % (prefix, stamp))
    os.makedirs(path, exist_ok=True)
    return path


def write_csv(path: str, fieldnames, rows) -> None:
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def write_json(path: str, data) -> None:
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2)


def topic_ready_or_exit(node, topics, timeout: float) -> None:
    if not require_topics(node, topics, timeout):
        raise SystemExit(2)
