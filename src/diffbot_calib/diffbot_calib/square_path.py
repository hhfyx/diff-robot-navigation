#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""5 x 5 m 方形路径标定：4 段直线 + 4 个 90° 左转，回到起点。

前置条件：
  * 车已能通过 /cmd_vel 遥控行驶与转向，/wheel/odom 正常发布（先跑 diffbot_base）。
  * 必须接电机电源，车轮落地；场地 >= 6 x 6 m 平整地面。
  * 地面用胶带标出 5 m 边长的方形与起点十字线；卷尺、量角器。
  * 话题：/cmd_vel、/wheel/odom；不需要雷达、IMU。

流程：
  1. 脚本按 odom 闭环：前进 5 m -> 左转 90°，重复 4 次。
  2. 输入卷尺实测边长、回到起点后的位置误差、朝向误差。
  3. 输出逐段 CSV 与汇总：边长尺度、闭环位置/朝向误差、建议轮半径。

结果写进哪个字段：
  * 边长尺度 = 实测边长 / odom 边长，用于校核 wheel_radius / 半径 multiplier。
  * 闭环位置误差用于验收（目标 <= 10 cm）；角度误差用于校核 wheel_separation。
  * 若直线与方形得到的半径建议不一致，优先检查打滑与左右轮差异，
    再分别用 left/right_wheel_radius_multiplier 修正。

用法：
  ros2 run diffbot_calib square_path
  ros2 run diffbot_calib square_path --side 5 --runs 1 --no-prompt
"""

import argparse
import math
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
    rotate_angle,
    spin_for,
    stats,
    topic_ready_or_exit,
    wait_for_odom,
    wrap_angle,
    write_csv,
    write_json,
)

FIELDS = [
    "run",
    "leg",
    "odom_side_m",
    "odom_turn_deg",
    "duration_s",
    "measured_side_m",
    "measured_final_error_m",
    "measured_heading_error_deg",
    "side_scale_measured_over_odom",
    "timed_out",
    "note",
]


def main(args=None):
    parser = argparse.ArgumentParser(
        description="5x5 m 方形路径标定（4 段直线 + 4 个 90 度左转）",
        epilog="没有 /wheel/odom 或没有数据时，等待超时后以退出码 2 结束。",
    )
    parser.add_argument("--side", type=float, default=5.0, help="边长 m")
    parser.add_argument("--speed", type=float, default=0.2, help="直线速度 m/s")
    parser.add_argument("--w", type=float, default=0.5, help="转向角速度 rad/s")
    parser.add_argument("--runs", type=int, default=1)
    parser.add_argument("--no-prompt", action="store_true",
                        help="不交互：以 odom 当实测（只验证脚本）")
    parser.add_argument("--wait-timeout", type=float, default=10.0)
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR)
    parser.add_argument("--current-radius", type=float, default=0.063)
    ns = parser.parse_args(args)

    rclpy.init()
    node = Node("square_path_calib")
    motion = None
    try:
        print("方形标定前置：接电机电源、车轮落地、场地 >=6x6 m，"
              "地面标出 5 m 方形与起点十字线。")
        topic_ready_or_exit(node, ["/wheel/odom"], ns.wait_timeout)

        buf = OdomBuffer()
        node.create_subscription(Odometry, "/wheel/odom", buf.callback, 10)
        motion = Motion(node, "/cmd_vel")

        if not wait_for_odom(node, buf, ns.wait_timeout):
            print("[错误] /wheel/odom 存在但 %.1f s 内没有有效数据，退出。"
                  % ns.wait_timeout)
            return 2

        out_dir = make_out_dir(ns.out_dir, "square")
        rows = []
        summaries = []

        for run in range(1, ns.runs + 1):
            print("\n第 %d/%d 圈：边长 %.2f m，速度 %.2f m/s"
                  % (run, ns.runs, ns.side, ns.speed))
            spin_for(node, 0.5, motion, 0.0, 0.0)
            start = buf.pose()
            if start is None:
                print("  未拿到起始 odom，跳过。")
                continue

            leg_rows = []
            for leg in range(1, 5):
                drive_timeout = ns.side / max(ns.speed, 0.01) * 3.0 + 20.0
                drive = drive_distance(
                    node, motion, buf, ns.side, ns.speed, drive_timeout
                )
                turn_timeout = (math.pi / 2.0) / max(ns.w, 0.01) * 3.0 + 20.0
                turn = rotate_angle(
                    node, motion, buf, math.pi / 2.0, ns.w, turn_timeout
                )
                if drive is None or turn is None:
                    print("  第 %d 段未拿到 odom，跳过该次。" % leg)
                    break

                odom_side = abs(drive["odom_distance"])
                odom_turn = math.degrees(turn["odom_angle"])
                print("  第 %d 段：odom %.3f m / %.2f°，直线 %.2f s，转向 %.2f s"
                      % (leg, odom_side, odom_turn,
                         drive["duration"], turn["duration"]))
                leg_rows.append({
                    "run": run,
                    "leg": leg,
                    "odom_side_m": odom_side,
                    "odom_turn_deg": odom_turn,
                    "duration_s": drive["duration"] + turn["duration"],
                    "measured_side_m": None,
                    "measured_final_error_m": None,
                    "measured_heading_error_deg": None,
                    "side_scale_measured_over_odom": None,
                    "timed_out": drive["timed_out"] or turn["timed_out"],
                    "note": "",
                })

            if not leg_rows:
                continue

            end = buf.pose()
            odom_error = None
            odom_heading = None
            if end is not None:
                odom_error = math.hypot(end[0] - start[0], end[1] - start[1])
                odom_heading = math.degrees(wrap_angle(end[2] - start[2]))
                print("  闭环：odom 位置误差 %.3f m，朝向误差 %+.2f°"
                      % (odom_error, odom_heading))

            measured_side = None
            measured_error = None
            measured_heading = None
            if ns.no_prompt:
                measured_side = sum(r["odom_side_m"] for r in leg_rows) / len(leg_rows)
                measured_error = odom_error
                measured_heading = odom_heading
                note = "no-prompt: 以 odom 当实测，仅验证脚本"
            else:
                note = ""
                measured_side = prompt_float(
                    "  卷尺实测边长 [m]（回车跳过）: ", default=None)
                measured_error = prompt_float(
                    "  回到起点后的实测位置误差 [m]（回车跳过）: ", default=None)
                measured_heading = prompt_float(
                    "  实测朝向误差 [deg]（回车跳过）: ", default=None)

            scale = None
            if measured_side is not None:
                mean_side = sum(r["odom_side_m"] for r in leg_rows) / len(leg_rows)
                if mean_side > 1e-6:
                    scale = measured_side / mean_side

            for row in leg_rows:
                row["measured_side_m"] = measured_side
                row["measured_final_error_m"] = measured_error
                row["measured_heading_error_deg"] = measured_heading
                row["side_scale_measured_over_odom"] = scale
                row["note"] = note

            rows.extend(leg_rows)
            summaries.append({
                "run": run,
                "odom_position_error_m": odom_error,
                "odom_heading_error_deg": odom_heading,
                "measured_position_error_m": measured_error,
                "measured_heading_error_deg": measured_heading,
                "side_scale": scale,
                "recommended_wheel_radius_m": (
                    ns.current_radius * scale if scale is not None else None
                ),
            })

        write_csv(os.path.join(out_dir, "square_runs.csv"), FIELDS, rows)

        valid_scales = [s["side_scale"] for s in summaries
                        if s["side_scale"] is not None]
        st = stats(valid_scales)
        summary = {
            "side_m": ns.side,
            "speed_mps": ns.speed,
            "w_radps": ns.w,
            "current_radius_m": ns.current_radius,
            "side_scale": st,
            "runs": summaries,
            "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "result_fields": {
                "wheel_radius": "diffbot_base.yaml wheel_radius",
                "multiplier": "ros2_control.yaml left/right_wheel_radius_multiplier",
                "acceptance": "终点位置误差 <= 0.10 m，朝向误差 <= 10 deg",
            },
        }
        if st is not None:
            summary["recommended_wheel_radius_m"] = ns.current_radius * st["mean"]
            print("\n边长尺度 %.4f ± %.4f（n=%d），建议轮半径 %.5f m"
                  % (st["mean"], st["std"], st["count"],
                     summary["recommended_wheel_radius_m"]))
        else:
            print("\n没有有效实测边长，无法给出推荐。")

        write_json(os.path.join(out_dir, "square_summary.json"), summary)
        summary_rows = [{
            "run": s["run"],
            "odom_position_error_m": s["odom_position_error_m"],
            "odom_heading_error_deg": s["odom_heading_error_deg"],
            "measured_position_error_m": s["measured_position_error_m"],
            "measured_heading_error_deg": s["measured_heading_error_deg"],
            "side_scale": s["side_scale"],
            "recommended_wheel_radius_m": s["recommended_wheel_radius_m"],
        } for s in summaries]
        write_csv(
            os.path.join(out_dir, "square_summary.csv"),
            ["run", "odom_position_error_m", "odom_heading_error_deg",
             "measured_position_error_m", "measured_heading_error_deg",
             "side_scale", "recommended_wheel_radius_m"],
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
