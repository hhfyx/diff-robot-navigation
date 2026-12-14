#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""IMU 静态分析：零偏、噪声、静止 yaw 漂移，条件允许时给 Allan 方差。

前置条件：
  * IMU 已上电并由驱动发布 /imu/data（100-200 Hz），车静止、水平放置。
  * 不需要接电机电源；不要碰车、不要有人在旁边走动/开关门。
  * 建议先预热 5 min 再开始 10 min 录制。
  * 设备名：IMU 的串口设备（如 /dev/imu）由驱动打开；本脚本只订阅话题。
  * 话题：/imu/data。

流程：
  1. 等待话题与首帧（超时报错退出，不空等）。
  2. 连续录制 --duration 秒（默认 600 s），每 10 s 打印进度。
  3. 计算三轴均值/标准差、yaw 漂移（°/min，两种口径）、Allan 方差。
  4. 输出 imu_raw.csv、imu_summary.json/csv、allan_gyro_z.csv。

结果写进哪个字段：
  * 陀螺零偏（gyro_mean）-> IMU 驱动自带 bias 配置（厂家 YAML 字段名各异）；
    驱动不支持时需要一个零偏校正节点。
  * 陀螺标准差 / Allan 偏差 -> 驱动 covariance 或 EKF 的 imu0 噪声权重。
  * yaw 漂移 -> 判断静止时 EKF 航向是否会持续漂移；若 >0.5 °/min 需先做零偏校正。
  * 注意：robot_localization 的 ekf.yaml 没有 bias 字段，不能直接“填进去”，
    只能通过驱动/预处理节点修正观测值。

用法：
  ros2 run diffbot_calib imu_static --duration 600
  ros2 run diffbot_calib imu_static --duration 30 --out-dir /tmp/imu_test
"""

import argparse
import csv
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from diffbot_calib.common import (
    DEFAULT_OUT_DIR,
    make_out_dir,
    topic_ready_or_exit,
    write_csv,
    write_json,
    yaw_from_quaternion,
)


def allan_deviation(times, rate, min_tau=1.0):
    """对速率序列做重叠 Allan 偏差；返回 [(tau_s, adev), ...]。

    先按中位采样间隔重采样到均匀网格，再按倍频程取 tau。
    """
    times = np.asarray(times, dtype=float)
    rate = np.asarray(rate, dtype=float)
    if len(times) < 10:
        return []

    dts = np.diff(times)
    dt = float(np.median(dts))
    if dt <= 0.0:
        return []

    t_uniform = np.arange(times[0], times[-1], dt)
    if len(t_uniform) < 20:
        return []
    rate_u = np.interp(t_uniform, times, rate)
    theta = np.cumsum(rate_u) * dt

    duration = times[-1] - times[0]
    taus = []
    tau = max(min_tau, 10.0 * dt)
    while tau <= duration / 10.0:
        taus.append(tau)
        tau *= 2.0

    result = []
    n = len(theta)
    for tau in taus:
        m = int(round(tau / dt))
        if m < 1 or n - 2 * m < 2:
            continue
        d = theta[2 * m:] - 2.0 * theta[m:-m] + theta[:-2 * m]
        avar = float(np.mean(d * d)) / (2.0 * (m * dt) ** 2)
        result.append((tau, math.sqrt(avar)))
    return result


def main(args=None):
    parser = argparse.ArgumentParser(
        description="IMU 静态分析：零偏、噪声、yaw 漂移、Allan 方差",
        epilog="没有 /imu/data 或没有数据时，等待超时后以退出码 2 结束。",
    )
    parser.add_argument("--topic", default="/imu/data")
    parser.add_argument("--duration", type=float, default=600.0,
                        help="录制时长 s（默认 600 = 10 min）")
    parser.add_argument("--wait-timeout", type=float, default=10.0,
                        help="等待话题/首帧/采样的超时 s")
    parser.add_argument("--min-samples", type=int, default=100)
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR)
    ns = parser.parse_args(args)

    rclpy.init()
    node = Node("imu_static_calib")
    samples = {"t": [], "gx": [], "gy": [], "gz": [],
               "ax": [], "ay": [], "az": [], "yaw": []}
    started = False

    def callback(msg: Imu):
        nonlocal started
        started = True
        samples["t"].append(time.monotonic())
        samples["gx"].append(msg.angular_velocity.x)
        samples["gy"].append(msg.angular_velocity.y)
        samples["gz"].append(msg.angular_velocity.z)
        samples["ax"].append(msg.linear_acceleration.x)
        samples["ay"].append(msg.linear_acceleration.y)
        samples["az"].append(msg.linear_acceleration.z)
        q = msg.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        samples["yaw"].append(yaw_from_quaternion(q) if norm > 0.5 else float("nan"))

    subscription = None
    try:
        print("IMU 静态分析前置：IMU 已上电并由驱动发布 %s；车静止、水平；"
              "不要碰车、不要走动。建议先预热 5 min。" % ns.topic)
        topic_ready_or_exit(node, [ns.topic], ns.wait_timeout)
        subscription = node.create_subscription(Imu, ns.topic, callback, 50)

        # 等首帧，超时退出
        t0 = time.monotonic()
        while not started and time.monotonic() - t0 < ns.wait_timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not started:
            print("[错误] %s 存在但 %.1f s 内没有消息，退出。"
                  % (ns.topic, ns.wait_timeout))
            return 2

        print("开始录制 %.0f s ..." % ns.duration)
        record_start = time.monotonic()
        last_print = record_start
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_print >= 10.0:
                last_print = now
                print("  已录 %.0f / %.0f s，%d 帧"
                      % (now - record_start, ns.duration, len(samples["t"])))
            if now - record_start >= ns.duration:
                break

        n = len(samples["t"])
        if n < ns.min_samples:
            print("[错误] 只收到 %d 帧（< %d），无法分析；检查 IMU 驱动频率/连接。"
                  % (n, ns.min_samples))
            return 3

        out_dir = make_out_dir(ns.out_dir, "imu_static")
        times = np.asarray(samples["t"], dtype=float)
        times -= times[0]
        gx = np.asarray(samples["gx"])
        gy = np.asarray(samples["gy"])
        gz = np.asarray(samples["gz"])
        ax = np.asarray(samples["ax"])
        ay = np.asarray(samples["ay"])
        az = np.asarray(samples["az"])
        yaw = np.asarray(samples["yaw"], dtype=float)

        rate_hz = (n - 1) / max(times[-1], 1e-9)
        gyro_mean = {"x": float(np.mean(gx)), "y": float(np.mean(gy)),
                     "z": float(np.mean(gz))}
        gyro_std = {"x": float(np.std(gx, ddof=1)), "y": float(np.std(gy, ddof=1)),
                    "z": float(np.std(gz, ddof=1))}
        accel_mean = {"x": float(np.mean(ax)), "y": float(np.mean(ay)),
                      "z": float(np.mean(az))}
        accel_std = {"x": float(np.std(ax, ddof=1)), "y": float(np.std(ay, ddof=1)),
                     "z": float(np.std(az, ddof=1))}

        drift_bias = gyro_mean["z"] * 180.0 / math.pi * 60.0

        valid_yaw = np.isfinite(yaw)
        drift_fit = None
        yaw_change = None
        if np.count_nonzero(valid_yaw) > 10:
            t_fit = times[valid_yaw]
            yaw_fit = np.unwrap(yaw[valid_yaw])
            slope, _ = np.polyfit(t_fit, yaw_fit, 1)
            drift_fit = float(slope * 180.0 / math.pi * 60.0)
            yaw_change = float(math.degrees(yaw_fit[-1] - yaw_fit[0]))

        allan = allan_deviation(times, gz)

        # 原始数据
        raw_path = os.path.join(out_dir, "imu_raw.csv")
        with open(raw_path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(["t_s", "gyro_x", "gyro_y", "gyro_z",
                             "accel_x", "accel_y", "accel_z", "yaw_deg"])
            for i in range(n):
                writer.writerow([
                    "%.6f" % times[i], "%.8f" % gx[i], "%.8f" % gy[i],
                    "%.8f" % gz[i], "%.8f" % ax[i], "%.8f" % ay[i],
                    "%.8f" % az[i],
                    "" if not np.isfinite(yaw[i]) else "%.6f" % math.degrees(yaw[i]),
                ])

        allan_rows = [{"tau_s": tau, "allan_deviation_rad_s": adev}
                      for tau, adev in allan]
        write_csv(
            os.path.join(out_dir, "allan_gyro_z.csv"),
            ["tau_s", "allan_deviation_rad_s"],
            allan_rows,
        )

        summary = {
            "topic": ns.topic,
            "duration_s": float(times[-1]),
            "samples": n,
            "rate_hz": float(rate_hz),
            "gyro_mean_rad_s": gyro_mean,
            "gyro_std_rad_s": gyro_std,
            "accel_mean_m_s2": accel_mean,
            "accel_std_m_s2": accel_std,
            "yaw_drift_deg_per_min_from_bias": float(drift_bias),
            "yaw_drift_deg_per_min_from_quaternion": drift_fit,
            "yaw_total_change_deg": yaw_change,
            "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "result_fields": {
                "gyro_bias": "IMU 驱动自带 bias 配置（字段名随厂家包）",
                "gyro_noise": "驱动 covariance / EKF imu0 权重",
                "yaw_drift": "静止航向漂移，>0.5 deg/min 建议先做零偏校正",
            },
        }
        write_json(os.path.join(out_dir, "imu_summary.json"), summary)

        summary_rows = []
        for axis in ["x", "y", "z"]:
            summary_rows.append({
                "metric": "gyro_mean_rad_s", "axis": axis,
                "value": gyro_mean[axis],
            })
            summary_rows.append({
                "metric": "gyro_std_rad_s", "axis": axis,
                "value": gyro_std[axis],
            })
            summary_rows.append({
                "metric": "accel_mean_m_s2", "axis": axis,
                "value": accel_mean[axis],
            })
            summary_rows.append({
                "metric": "accel_std_m_s2", "axis": axis,
                "value": accel_std[axis],
            })
        summary_rows.append({
            "metric": "yaw_drift_deg_per_min_from_bias", "axis": "z",
            "value": drift_bias,
        })
        summary_rows.append({
            "metric": "yaw_drift_deg_per_min_from_quaternion", "axis": "z",
            "value": drift_fit,
        })
        write_csv(
            os.path.join(out_dir, "imu_summary.csv"),
            ["metric", "axis", "value"],
            summary_rows,
        )

        print("\n样本 %d 帧，%.1f s，平均 %.1f Hz" % (n, times[-1], rate_hz))
        print("陀螺零偏 [rad/s]：x=%+.6f y=%+.6f z=%+.6f"
              % (gyro_mean["x"], gyro_mean["y"], gyro_mean["z"]))
        print("陀螺标准差 [rad/s]：x=%.6f y=%.6f z=%.6f"
              % (gyro_std["x"], gyro_std["y"], gyro_std["z"]))
        print("加计均值 [m/s^2]：x=%+.4f y=%+.4f z=%+.4f"
              % (accel_mean["x"], accel_mean["y"], accel_mean["z"]))
        print("静止 yaw 漂移：按零偏 %.3f °/min；按四元数拟合 %s"
              % (drift_bias,
                 "%.3f °/min" % drift_fit if drift_fit is not None else "无有效姿态"))
        print("Allan 方差点：%d 个（见 allan_gyro_z.csv）" % len(allan))
        print("\n结果字段：陀螺零偏 -> IMU 驱动 bias 配置；噪声 -> 驱动 covariance/"
              "EKF imu0 权重；ekf.yaml 本身没有 bias 字段。")
        print("输出目录：%s" % out_dir)
        return 0
    finally:
        if subscription is not None:
            node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
