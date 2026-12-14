#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""模拟 STM32 固件的串口行为，用于没有实车时验证 diffbot_base。

行为与 firmware/Src/protocol.c 对齐：
  * 接收 "V <v> <w>"、"S"、"Z"（P/R/? 只回 OK，不参与运动）。
  * 50 Hz 上报 T,ms,vL,vR,tgtL,tgtR,tickL,tickR,dutyL,dutyR,lost。
  * 500 ms 没收到 V 自动停车并把 lost 置 1。
  * 用理想差速模型积分 tick：vL=v-w*b/2，vR=v+w*b/2，
    tick += v*dt*CPR/(2*pi*r)。

它只用于验证“协议解析 + 里程计换算 + 节点时序”，不代表真实电机动力学。

用法（通常由 tools/verify_socat.sh 调用）：
  python3 tools/fake_firmware.py --port /tmp/xxx/fw
"""

import argparse
import math
import sys
import time

import serial


class FakeFirmware:
    def __init__(self, ns):
        self.ns = ns
        self.ser = serial.Serial(ns.port, ns.baud, timeout=0.002, write_timeout=0.2)
        self.buffer = b""

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd = time.monotonic()

        self.tick_l = 0.0
        self.tick_r = 0.0
        self.last_integrate = time.monotonic()
        self.start = time.monotonic()
        self.next_frame = self.start
        self.last_pos_l = 0
        self.last_pos_r = 0

        self.meters_per_count = (
            2.0 * math.pi * ns.wheel_radius / ns.counts_per_rev
        )
        self._log = open(ns.log, "w", encoding="utf-8") if ns.log else None
        self._log_line("fake_firmware start port=%s" % ns.port)

    def _log_line(self, text):
        if self._log:
            self._log.write("%.3f %s\n" % (time.monotonic() - self.start, text))
            self._log.flush()

    def _handle_line(self, line):
        line = line.strip()
        if not line:
            return
        self._log_line("RX %s" % line)

        if line[0] in ("V", "v"):
            parts = line.split()
            try:
                v = float(parts[1])
                w = float(parts[2])
            except (IndexError, ValueError):
                return
            self.cmd_v = v
            self.cmd_w = w
            self.last_cmd = time.monotonic()
        elif line[0] in ("S", "s"):
            self.cmd_v = 0.0
            self.cmd_w = 0.0
            self.last_cmd = time.monotonic()
        elif line[0] in ("Z", "z"):
            self.tick_l = 0.0
            self.tick_r = 0.0
            self.last_pos_l = 0
            self.last_pos_r = 0
            self.last_cmd = time.monotonic()

    def _read(self):
        data = self.ser.read(4096)
        if not data:
            return
        self.buffer += data
        while b"\n" in self.buffer:
            raw, self.buffer = self.buffer.split(b"\n", 1)
            self._handle_line(raw.decode("ascii", errors="ignore"))

    def _step(self, now):
        dt = now - self.last_integrate
        self.last_integrate = now
        if dt <= 0.0:
            return

        lost = (now - self.last_cmd) > 0.5
        v = 0.0 if lost else self.cmd_v
        w = 0.0 if lost else self.cmd_w

        half = self.ns.wheel_separation * 0.5
        v_l = v - w * half
        v_r = v + w * half

        self.tick_l += v_l * dt / self.meters_per_count
        self.tick_r += v_r * dt / self.meters_per_count

        if now >= self.next_frame:
            self.next_frame += 1.0 / self.ns.rate
            ms = int((now - self.start) * 1000.0) & 0x7FFFFFFF
            line = "T,%d,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d\r\n" % (
                ms, v_l, v_r, v_l, v_r,
                int(round(self.tick_l)), int(round(self.tick_r)),
                int(1000 * v_l / 0.8), int(1000 * v_r / 0.8),
                1 if lost else 0,
            )
            self.ser.write(line.encode("ascii"))

    def run(self):
        deadline = self.start + self.ns.duration if self.ns.duration > 0 else None
        while deadline is None or time.monotonic() < deadline:
            self._read()
            self._step(time.monotonic())
            time.sleep(0.002)
        self._log_line("fake_firmware exit")

    def close(self):
        try:
            self.ser.close()
        finally:
            if self._log:
                self._log.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description="模拟 STM32 差速底盘固件")
    parser.add_argument("--port", required=True, help="socat 的固件侧 pty")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--rate", type=float, default=50.0, help="遥测频率 Hz")
    parser.add_argument("--wheel-separation", type=float, default=0.4223)
    parser.add_argument("--wheel-radius", type=float, default=0.063)
    parser.add_argument("--counts-per-rev", type=float, default=1600.0)
    parser.add_argument("--duration", type=float, default=0.0,
                        help="运行时长 s；0=一直运行")
    parser.add_argument("--log", default="", help="可选：命令/时间日志路径")
    ns = parser.parse_args(argv)

    fw = FakeFirmware(ns)
    try:
        fw.run()
    except KeyboardInterrupt:
        pass
    finally:
        fw.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
