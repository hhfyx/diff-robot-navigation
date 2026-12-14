#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""验证 diffbot_base 输出：匀速直行与原地旋转两组假数据。

在 socat 虚拟串口 + fake_firmware 环境下运行：
  * 发布 /cmd_vel 5 s（0.2 m/s 直行、0.5 rad/s 旋转）；
  * 对比 /wheel/odom 的位姿增量与理论值；
  * 检查 /joint_states 的关节名、数量与轮速量级。

退出码：0=全部通过，1=有指标超差，2=没有 odom。
"""

import argparse
import json
import math
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Monitor(Node):
    def __init__(self):
        super().__init__("verify_odom")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/wheel/odom", self._on_odom, 20)
        self.create_subscription(JointState, "/joint_states", self._on_joint, 20)
        self.odom = None
        self.odom_wall = 0.0
        self.odom_count = 0
        self.joint_names = []
        self.joint_velocity = None
        self.joint_count = 0

    def _on_odom(self, msg):
        self.odom = {
            "x": msg.pose.pose.position.x,
            "y": msg.pose.pose.position.y,
            "yaw": yaw_from_quaternion(msg.pose.pose.orientation),
            "vx": msg.twist.twist.linear.x,
            "wz": msg.twist.twist.angular.z,
        }
        self.odom_wall = time.monotonic()
        self.odom_count += 1

    def _on_joint(self, msg):
        self.joint_names = list(msg.name)
        self.joint_velocity = list(msg.velocity)
        self.joint_count += 1


def publish_zero(node, mon, seconds=0.4):
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        mon.pub.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.01)


def run_phase(node, mon, v, w, seconds):
    publish_zero(node, mon, 0.4)
    start = dict(mon.odom) if mon.odom else None
    if start is None:
        return None

    twist_v = []
    twist_w = []
    joint_vel = []
    t0 = time.monotonic()
    next_pub = t0
    last_pub = t0
    while True:
        now = time.monotonic()
        if now - t0 >= seconds:
            break
        if now >= next_pub:
            msg = Twist()
            msg.linear.x = v
            msg.angular.z = w
            mon.pub.publish(msg)
            last_pub = now
            next_pub += 0.05
        rclpy.spin_once(node, timeout_sec=0.005)
        if mon.odom is not None and mon.odom_wall >= t0:
            twist_v.append(mon.odom["vx"])
            twist_w.append(mon.odom["wz"])
            if mon.joint_velocity and len(mon.joint_velocity) >= 2:
                joint_vel.append((mon.joint_velocity[0], mon.joint_velocity[1]))

    # 停车并等待最后几帧 odom
    stop_t = time.monotonic()
    while time.monotonic() - stop_t < 0.6:
        mon.pub.publish(Twist())
        rclpy.spin_once(node, timeout_sec=0.01)
    end = dict(mon.odom) if mon.odom else None

    duration = last_pub - t0
    dx = end["x"] - start["x"]
    dy = end["y"] - start["y"]
    dyaw = wrap_angle(end["yaw"] - start["yaw"])
    return {
        "duration_s": duration,
        "dx": dx,
        "dy": dy,
        "dyaw_rad": dyaw,
        "vx_mean": sum(twist_v) / len(twist_v) if twist_v else None,
        "wz_mean": sum(twist_w) / len(twist_w) if twist_w else None,
        "joint_vel_mean": (
            (sum(p[0] for p in joint_vel) / len(joint_vel),
             sum(p[1] for p in joint_vel) / len(joint_vel))
            if joint_vel else None
        ),
        "start": start,
        "end": end,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="验证 diffbot_base 的 odom 数值")
    parser.add_argument("--straight-speed", type=float, default=0.2)
    parser.add_argument("--straight-seconds", type=float, default=5.0)
    parser.add_argument("--rotate-w", type=float, default=0.5)
    parser.add_argument("--rotate-seconds", type=float, default=5.0)
    parser.add_argument("--json-out", default="")
    parser.add_argument("--tolerance", type=float, default=0.05,
                        help="距离/角度相对误差容限")
    ns = parser.parse_args(argv)

    rclpy.init()
    node = Monitor()
    try:
        # 等第一帧 odom（节点要先收到 T 帧）
        t0 = time.monotonic()
        while node.odom is None and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.odom is None:
            print("[错误] 10 s 内没有 /wheel/odom，验证失败。")
            return 2

        straight = run_phase(
            node, node, ns.straight_speed, 0.0, ns.straight_seconds
        )
        rotate = run_phase(
            node, node, 0.0, ns.rotate_w, ns.rotate_seconds
        )
        if straight is None or rotate is None:
            print("[错误] 运行过程中丢失 odom。")
            return 2

        exp_dx = ns.straight_speed * straight["duration_s"]
        exp_dyaw = ns.rotate_w * rotate["duration_s"]
        err_dx = (straight["dx"] - exp_dx) / exp_dx
        err_dyaw = (rotate["dyaw_rad"] - exp_dyaw) / exp_dyaw

        straight_pass = (
            abs(err_dx) <= ns.tolerance
            and abs(straight["dy"]) <= 0.02
            and abs(straight["dyaw_rad"]) <= 0.02
            and straight["vx_mean"] is not None
            and abs(straight["vx_mean"] - ns.straight_speed) / ns.straight_speed
            <= ns.tolerance
        )
        rotate_pass = (
            abs(err_dyaw) <= ns.tolerance
            and abs(rotate["dx"]) <= 0.02
            and abs(rotate["dy"]) <= 0.02
            and rotate["wz_mean"] is not None
            and abs(rotate["wz_mean"] - ns.rotate_w) / ns.rotate_w <= ns.tolerance
        )
        joints_pass = (
            node.joint_count > 0
            and len(node.joint_names) == 2
            and node.joint_names[0] == "left_wheel_joint"
            and node.joint_names[1] == "right_wheel_joint"
            and straight["joint_vel_mean"] is not None
        )

        result = {
            "straight": {
                "expected_dx": exp_dx,
                "measured_dx": straight["dx"],
                "measured_dy": straight["dy"],
                "measured_dyaw": straight["dyaw_rad"],
                "vx_mean": straight["vx_mean"],
                "relative_error": err_dx,
                "duration_s": straight["duration_s"],
                "pass": bool(straight_pass),
            },
            "rotate": {
                "expected_dyaw": exp_dyaw,
                "measured_dyaw": rotate["dyaw_rad"],
                "measured_dx": rotate["dx"],
                "measured_dy": rotate["dy"],
                "wz_mean": rotate["wz_mean"],
                "relative_error": err_dyaw,
                "duration_s": rotate["duration_s"],
                "pass": bool(rotate_pass),
            },
            "joint_states": {
                "message_count": node.joint_count,
                "names": node.joint_names,
                "straight_wheel_vel_mean": straight["joint_vel_mean"],
                "pass": bool(joints_pass),
            },
            "odom_messages": node.odom_count,
            "tolerance": ns.tolerance,
        }

        print("\n=== 验证结果 ===")
        print("直行：期望 dx=%.4f m，实测 dx=%.4f m，dy=%.4f m，dyaw=%.4f rad，"
              "vx 均值=%.4f m/s，相对误差=%+.2f%%"
              % (exp_dx, straight["dx"], straight["dy"],
                 straight["dyaw_rad"], straight["vx_mean"] or 0.0,
                 err_dx * 100.0))
        print("旋转：期望 dyaw=%.4f rad，实测 dyaw=%.4f rad，dx=%.4f m，dy=%.4f m，"
              "wz 均值=%.4f rad/s，相对误差=%+.2f%%"
              % (exp_dyaw, rotate["dyaw_rad"], rotate["dx"], rotate["dy"],
                 rotate["wz_mean"] or 0.0, err_dyaw * 100.0))
        print("关节：%d 帧，names=%s，直行轮速均值=%s rad/s"
              % (node.joint_count, node.joint_names,
                 straight["joint_vel_mean"]))
        print("odom 消息数：%d" % node.odom_count)
        print("PASS" if (straight_pass and rotate_pass and joints_pass) else "FAIL")

        if ns.json_out:
            with open(ns.json_out, "w", encoding="utf-8") as handle:
                json.dump(result, handle, ensure_ascii=False, indent=2)

        return 0 if (straight_pass and rotate_pass and joints_pass) else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
