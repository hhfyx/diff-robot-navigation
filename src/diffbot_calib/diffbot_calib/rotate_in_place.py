#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""原地旋转标定：10 圈、90°、360°。

前置条件：
  * 车已能通过 /cmd_vel 遥控旋转，/wheel/odom 正常发布（先跑 diffbot_base）。
  * 必须接电机电源，车轮落地；场地中央留出 >= 1 m 半径空地。
  * 地面画出车头基准线 / 角度刻度；设备/话题：/cmd_vel、/wheel/odom。
  * 不使用 IMU 也可以做；IMU 接入后可用 yaw 做更准的独立参考。

流程：
  1. 按 odom 闭环原地旋转到目标角度后停车。
  2. 输入地面刻度/量角器读到的实际角度（10 圈模式输入实际圈数）。
  3. 输出逐次 CSV 与汇总：实测/odom 角度尺度、建议轮距。

结果写进哪个字段：
  * 角度尺度 = 实测角度 / odom 角度。
  * 建议 wheel_separation = 当前轮距 × (odom 角度 / 实测角度)。
  * 最终填：firmware/Inc/board.h 的 WHEEL_SEPARATION_M（固件反解与上报都用它）、
    diffbot_base.yaml 的 wheel_separation、URDF wheel_separation、
    ros2_control.yaml 的 wheel_separation / wheel_separation_multiplier。
  * 只改上位机不改固件时，固件仍会用旧轮距做速度反解，转向仍偏。

用法：
  ros2 run diffbot_calib rotate_in_place
  ros2 run diffbot_calib rotate_in_place --modes 90 360 --repeats 3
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
    make_out_dir,
    prompt_float,
    rotate_angle,
    spin_for,
    stats,
    topic_ready_or_exit,
    wait_for_odom,
    write_csv,
    write_json,
)

FIELDS = [
    "run",
    "mode",
    "target_deg",
    "odom_deg",
    "measured_deg",
    "scale_measured_over_odom",
    "recommended_separation_m",
    "deviation_pct",
    "duration_s",
    "w_radps",
    "timed_out",
    "note",
]

MODES = {
    "ten": 10.0 * 360.0,
    "90": 90.0,
    "360": 360.0,
}


def main(args=None):
    parser = argparse.ArgumentParser(
        description="原地旋转标定：10 圈 / 90° / 360°",
        epilog="没有 /wheel/odom 或没有数据时，等待超时后以退出码 2 结束。",
    )
    parser.add_argument("--modes", nargs="+", choices=sorted(MODES.keys()),
                        default=["ten", "90", "360"], help="要做的角度组合")
    parser.add_argument("--w", type=float, default=0.5, help="角速度 rad/s")
    parser.add_argument("--repeats", type=int, default=1, help="每个角度次数")
    parser.add_argument("--no-prompt", action="store_true",
                        help="不交互：以 odom 角度当实测（只验证脚本）")
    parser.add_argument("--wait-timeout", type=float, default=10.0)
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR)
    parser.add_argument("--current-separation", type=float, default=0.4223,
                        help="当前轮距 m，用于给出建议值")
    ns = parser.parse_args(args)

    rclpy.init()
    node = Node("rotate_in_place_calib")
    motion = None
    try:
        print("旋转标定前置：接电机电源、车轮落地、中央留 >=1 m 空地，"
              "地面画出车头基准线与角度刻度。")
        topic_ready_or_exit(node, ["/wheel/odom"], ns.wait_timeout)

        buf = OdomBuffer()
        node.create_subscription(Odometry, "/wheel/odom", buf.callback, 10)
        motion = Motion(node, "/cmd_vel")

        if not wait_for_odom(node, buf, ns.wait_timeout):
            print("[错误] /wheel/odom 存在但 %.1f s 内没有有效数据，退出。"
                  % ns.wait_timeout)
            return 2

        out_dir = make_out_dir(ns.out_dir, "rotate")
        rows = []

        for mode in ns.modes:
            target_deg = MODES[mode]
            target_rad = math.radians(target_deg)
            for run in range(1, ns.repeats + 1):
                print("\n[%s] 第 %d/%d 次：目标 %.1f°，w=%.2f rad/s"
                      % (mode, run, ns.repeats, target_deg, ns.w))
                spin_for(node, 0.5, motion, 0.0, 0.0)

                timeout = abs(target_rad) / max(ns.w, 0.01) * 3.0 + 30.0
                result = rotate_angle(
                    node, motion, buf, target_rad, ns.w, timeout
                )
                if result is None:
                    print("  未拿到 odom，跳过该次。")
                    continue

                odom_deg = math.degrees(result["odom_angle"])
                measured_deg = None
                note = ""
                if ns.no_prompt:
                    measured_deg = odom_deg
                    note = "no-prompt: 以 odom 当实测，scale 必为 1，仅验证脚本"
                elif mode == "ten":
                    revs = prompt_float(
                        "  地面基准读到的实际圈数（如 9.95，回车跳过）: ",
                        default=None,
                    )
                    if revs is not None:
                        measured_deg = revs * 360.0
                else:
                    measured_deg = prompt_float(
                        "  量角器/地面刻度读到的实际角度 [deg]（回车跳过）: ",
                        default=None,
                    )

                scale = None
                recommended_b = None
                deviation = None
                if measured_deg is not None and abs(odom_deg) > 1e-6:
                    scale = measured_deg / odom_deg
                    recommended_b = ns.current_separation * odom_deg / measured_deg
                    deviation = (odom_deg - measured_deg) / measured_deg * 100.0

                print("  odom=%.2f°，耗时 %.2f s，实测=%s，尺度=%s，建议轮距=%s"
                      % (odom_deg, result["duration"],
                         "%.2f°" % measured_deg if measured_deg is not None else "-",
                         "%.4f" % scale if scale is not None else "-",
                         "%.4f m" % recommended_b if recommended_b is not None else "-"))

                rows.append({
                    "run": run,
                    "mode": mode,
                    "target_deg": target_deg,
                    "odom_deg": odom_deg,
                    "measured_deg": measured_deg,
                    "scale_measured_over_odom": scale,
                    "recommended_separation_m": recommended_b,
                    "deviation_pct": deviation,
                    "duration_s": result["duration"],
                    "w_radps": ns.w,
                    "timed_out": result["timed_out"],
                    "note": note,
                })

        write_csv(os.path.join(out_dir, "rotate_runs.csv"), FIELDS, rows)

        valid = [r for r in rows
                 if r["recommended_separation_m"] is not None]
        summary = {
            "current_separation_m": ns.current_separation,
            "w_radps": ns.w,
            "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "result_fields": {
                "wheel_separation": "board.h WHEEL_SEPARATION_M / "
                                    "diffbot_base.yaml wheel_separation",
                "urdf": "diff_chassis.urdf.xacro wheel_separation",
                "multiplier": "ros2_control.yaml wheel_separation_multiplier",
            },
        }
        summary_rows = []
        for name in ["ten", "90", "360", "overall"]:
            subset = valid if name == "overall" else [
                r for r in valid if r["mode"] == name
            ]
            st = stats([r["recommended_separation_m"] for r in subset])
            item = {"group": name, "recommended_separation": st}
            if st is not None:
                mean_abs_dev = sum(abs(r["deviation_pct"]) for r in subset) / len(subset)
                item["mean_abs_deviation_pct"] = mean_abs_dev
                print("\n[%s] 建议轮距 %.4f ± %.4f m（n=%d），平均角度偏差 %.2f%%"
                      % (name, st["mean"], st["std"], st["count"], mean_abs_dev))
            else:
                print("\n[%s] 没有有效实测值，无法给出推荐。" % name)
            summary[name] = item
            summary_rows.append({
                "group": name,
                "count": st["count"] if st else 0,
                "recommended_separation_mean_m": st["mean"] if st else None,
                "recommended_separation_std_m": st["std"] if st else None,
                "mean_abs_deviation_pct": item.get("mean_abs_deviation_pct"),
            })

        write_json(os.path.join(out_dir, "rotate_summary.json"), summary)
        write_csv(
            os.path.join(out_dir, "rotate_summary.csv"),
            ["group", "count", "recommended_separation_mean_m",
             "recommended_separation_std_m", "mean_abs_deviation_pct"],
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
