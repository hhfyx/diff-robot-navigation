#!/usr/bin/env python3
"""向虚拟串口写"协议 A"（0x55 帧）的 IMU 数据，用于无硬件验证 imu_driver。

⚠️ 这是测试数据发生器，不是 H30 mini 的真实协议实现；它和 imu_driver.py
   的候选协议 A 共用同一套假设，因此只能证明"解析器自洽 + ROS 链路正确"，
   不能证明 H30 mini 真的发这种帧。

用法：
    python3 fake_imu_serial.py --port /tmp/fw --rate 100 --duration 30
"""

import argparse
import math
import struct
import sys
import time

GRAVITY = 9.80665
ACC_RANGE_G = 16.0
GYRO_RANGE_DPS = 2000.0
ANGLE_RANGE_DEG = 180.0


def _to_raw(value, full_range):
    raw = int(round(value / full_range * 32768.0))
    return max(-32768, min(32767, raw))


def _frame(frame_type, values):
    payload = b"".join(struct.pack("<h", v) for v in values)
    body = bytes([0x55, frame_type]) + payload
    checksum = sum(body) & 0xFF
    return body + bytes([checksum])


def build_frames(acc_z, gyro_z, yaw):
    acc = _frame(0x51, [0, 0, _to_raw(acc_z, ACC_RANGE_G * GRAVITY), 0])
    gyro = _frame(0x52, [0, 0, _to_raw(math.degrees(gyro_z), GYRO_RANGE_DPS), 0])
    angle = _frame(0x53, [0, 0, _to_raw(math.degrees(yaw), ANGLE_RANGE_DEG), 0])
    return acc + gyro + angle


def main():
    parser = argparse.ArgumentParser(description="协议 A 假 IMU")
    parser.add_argument("--port", required=True)
    parser.add_argument("--rate", type=float, default=100.0)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--acc-z", type=float, default=GRAVITY)
    parser.add_argument("--gyro-z", type=float, default=0.5)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--wait", type=float, default=10.0, help="等串口出现的最长秒数")
    args = parser.parse_args()

    try:
        import serial
    except ImportError:
        print("缺少 pyserial", file=sys.stderr)
        return 2

    deadline = time.monotonic() + args.wait
    while not __import__("os").path.exists(args.port):
        if time.monotonic() > deadline:
            print("等待串口超时：%s" % args.port, file=sys.stderr)
            return 2
        time.sleep(0.05)

    payload = build_frames(args.acc_z, args.gyro_z, args.yaw)
    with serial.Serial(args.port, 115200, timeout=0.2) as port:
        print("FAKE_IMU_START port=%s rate=%.0f acc_z=%.3f gyro_z=%.3f"
              % (args.port, args.rate, args.acc_z, args.gyro_z), flush=True)
        period = 1.0 / args.rate
        start = time.monotonic()
        next_tick = start
        while time.monotonic() - start < args.duration:
            port.write(payload)
            port.flush()
            next_tick += period
            sleep = next_tick - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
    print("FAKE_IMU_DONE", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
