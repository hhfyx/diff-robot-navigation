#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""直线 10 m 标定（前进/后退各 3 次）。

前置条件：
  * 车已能通过 /cmd_vel 遥控行驶，/wheel/odom 正常发布（先跑 diffbot_base）。
  * 必须接电机电源，车轮落地。
  * 场地：沿行驶方向至少 11 m 直线，地面用胶带标出起点与 10 m 终点。
  * 设备/话题：/cmd_vel、/wheel/odom；不需要雷达、IMU。

流程：
  1. 按 odom 闭环走到 10 m 处停车（脚本自己判断）。
  2. 用卷尺量实际走过的距离并输入（直接回车=跳过该次）。
  3. 输出逐次 CSV 与汇总：实测/odom 尺度因子、偏差百分比、建议轮半径。

结果写进哪个字段：
  * 尺度因子 = 实测距离 / odom 距离。
  * 建议 wheel_radius = 当前 wheel_radius × 平均尺度因子。
  * 最终填：diffbot_base/config/diffbot_base.yaml 的 wheel_radius；实车固件
    firmware/Inc/board.h 的 WHEEL_RADIUS_M；ros2_control.yaml 的
    left/right_wheel_radius_multiplier（若走 ros2_control）。
  * 注意：直线尺度会同时受轮半径、打滑、左右轮差异影响；CPR 需先用
    手转 10 圈的静态方法单独标定。

用法：
  ros2 run diffbot_calib straight_line
  ros2 run diffbot_calib straight_line --distance 10 --runs 3 --no-prompt
"""

import argparse
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from diffbot_calib.common import (
    DEFAULT_OUT_DIR,
    Motion,
    OdomBuffer,
    drive_distance,
    make_out_dir,
    prompt_float,
    spin_for,
    stats,
    topic_ready_or_exit,
    wait_for_odom,
    write_csv,
    write_json,
)

FIELDS = [
    "run",
    "direction",
    "target_m",
    "odom_m",
    "measured_m",
    "scale_measured_over_odom",
    "deviation_pct",
    "duration_s",
    "speed_mps",
    "timed_out",
    "note",
]


def main(args=None):
    parser = argparse.ArgumentParser(
        description="直线 10 m 标定：前进/后退各 N 次，输出实测 vs odom 尺度因子",
        epilog="没有 /wheel/odom 或没有数据时，等待超时后以退出码 2 结束。",
    )
    parser.add_argument("--distance", type=float, default=10.0, help="单次目标距离 m")
    parser.add_argument("--speed", type=float, default=0.2, help="行驶速度 m/s")
    parser.add_argument("--runs", type=int, default=3, help="每个方向次数")
    parser.add_argument("--no-reverse", action="store_true", help="只做前进")
    parser.add_argument("--no-prompt", action="store_true",
                        help="不交互：以 odom 距离当实测（只验证脚本，不能当标定）")
    parser.add_argument("--wait-timeout", type=float, default=10.0,
                        help="等待 /wheel/odom 话题与首帧的超时 s")
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR, help="输出根目录")
    parser.add_argument("--current-radius", type=float, default=0.063,
                        help="当前使用的轮半径 m，用于给出建议值")
    ns = parser.parse_args(args)

    rclpy.init()
    node = Node("straight_line_calib")
    out_dir = None
    motion = None
    try:
        print("直线标定前置：接电机电源、车轮落地、场地沿行驶方向 >= 11 m，"
              "地面标出起点与 10 m 终点。")
        topic_ready_or_exit(node, ["/wheel/odom"], ns.wait_timeout)

        buf = OdomBuffer()
        node.create_subscription(Odometry, "/wheel/odom", buf.callback, 10)
        motion = Motion(node, "/cmd_vel")

        if not wait_for_odom(node, buf, ns.wait_timeout):
            print("[错误] /wheel/odom 存在但 %.1f s 内没有有效数据，退出。"
                  % ns.wait_timeout)
            return 2

        out_dir = make_out_dir(ns.out_dir, "straight")
        rows = []
        directions = [("forward", 1.0)]
        if not ns.no_reverse:
            directions.append(("backward", -1.0))

        for direction_name, sign in directions:
            for run in range(1, ns.runs + 1):
                print("\n[%s] 第 %d/%d 次：目标 %.2f m，速度 %.2f m/s"
                      % (direction_name, run, ns.runs, ns.distance, ns.speed))
                spin_for(node, 0.5, motion, 0.0, 0.0)

                timeout = ns.distance / max(ns.speed, 0.01) * 3.0 + 20.0
                result = drive_distance(
                    node, motion, buf, sign * ns.distance, ns.speed, timeout
                )
                if result is None:
                    print("  未拿到 odom，跳过该次。")
                    rows.append({
                        "run": run, "direction": direction_name,
                        "target_m": sign * ns.distance, "odom_m": None,
                        "measured_m": None, "scale_measured_over_odom": None,
                        "deviation_pct": None, "duration_s": None,
                        "speed_mps": ns.speed, "timed_out": True,
                        "note": "no odom",
                    })
                    continue

                odom_distance = result["odom_distance"]
                measured = None
                note = ""
                if ns.no_prompt:
                    measured = abs(odom_distance)
                    note = "no-prompt: 以 odom 当实测，scale 必为 1，仅验证脚本"
                else:
                    measured = prompt_float(
                        "  卷尺实测距离 [m]（直接回车跳过）: ", default=None
                    )

                scale = None
                deviation = None
                if measured is not None and abs(odom_distance) > 1e-6:
                    scale = measured / abs(odom_distance)
                    deviation = (odom_distance - measured) / measured * 100.0

                print("  odom=%.3f m，耗时 %.2f s，实测=%s，尺度=%s，偏差=%s"
                      % (odom_distance, result["duration"],
                         "%.3f" % measured if measured is not None else "-",
                         "%.4f" % scale if scale is not None else "-",
                         "%+.2f%%" % deviation if deviation is not None else "-"))

                rows.append({
                    "run": run,
                    "direction": direction_name,
                    "target_m": sign * ns.distance,
                    "odom_m": odom_distance,
                    "measured_m": measured,
                    "scale_measured_over_odom": scale,
                    "deviation_pct": deviation,
                    "duration_s": result["duration"],
                    "speed_mps": ns.speed,
                    "timed_out": result["timed_out"],
                    "note": note,
                })

        write_csv(os.path.join(out_dir, "straight_runs.csv"), FIELDS, rows)

        valid = [r for r in rows if r["scale_measured_over_odom"] is not None]
        summary = {"distance_m": ns.distance, "speed_mps": ns.speed,
                   "current_radius_m": ns.current_radius}
        summary_rows = []
        for name in ["forward", "backward", "overall"]:
            subset = valid if name == "overall" else [
                r for r in valid if r["direction"] == name
            ]
            st = stats([r["scale_measured_over_odom"] for r in subset])
            item = {"group": name, "scale": st}
            if st is not None:
                item["recommended_wheel_radius_m"] = ns.current_radius * st["mean"]
                item["mean_abs_deviation_pct"] = (
                    sum(abs(r["deviation_pct"]) for r in subset) / len(subset)
                )
                print("\n[%s] 尺度均值 %.4f ± %.4f（n=%d），建议轮半径 %.5f m，"
                      "平均绝对偏差 %.2f%%"
                      % (name, st["mean"], st["std"], st["count"],
                         item["recommended_wheel_radius_m"],
                         item["mean_abs_deviation_pct"]))
            else:
                print("\n[%s] 没有有效实测值，无法给出推荐。" % name)
            summary[name] = item
            summary_rows.append({
                "group": name,
                "count": st["count"] if st else 0,
                "scale_mean": st["mean"] if st else None,
                "scale_std": st["std"] if st else None,
                "recommended_wheel_radius_m": item.get("recommended_wheel_radius_m"),
                "mean_abs_deviation_pct": item.get("mean_abs_deviation_pct"),
            })

        summary["generated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        summary["result_fields"] = {
            "wheel_radius": "diffbot_base.yaml wheel_radius / board.h WHEEL_RADIUS_M",
            "multiplier": "ros2_control.yaml left/right_wheel_radius_multiplier",
        }
        write_json(os.path.join(out_dir, "straight_summary.json"), summary)
        write_csv(
            os.path.join(out_dir, "straight_summary.csv"),
            ["group", "count", "scale_mean", "scale_std",
             "recommended_wheel_radius_m", "mean_abs_deviation_pct"],
            summary_rows,
        )
        print("\n输出目录：%s" % out_dir)
        return 0
    finally:
        if motion is not None:
            motion.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
