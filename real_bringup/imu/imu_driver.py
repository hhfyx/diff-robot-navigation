#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""H30 mini IMU 接入骨架：串口读帧 -> /imu/data。

⚠️ 协议状态：**未与厂家资料核对**。
   本文件按最常见的 WIT/WHEELTEC 姿态模块帧格式（0x55 帧头、11 字节、
   0x51 加速度 / 0x52 角速度 / 0x53 角度）实现协议 A，用于先把 ROS 侧链路
   （话题、frame_id、频率、协方差、EKF 接入）打通。拿到 H30 mini 的厂家
   手册后，只需替换 WitFrameParser，节点其余部分不动：
     * 若帧格式不同（例如 ASCII 行协议、0xAA 帧头、CRC16 校验），
       在 Protocol 里加一个分支；
     * 波特率必须按手册确认（候选 115200 / 460800 / 921600），
       本节点默认 115200，参数可改，不做猜测式自适应。

发布约定（规格书 4.3）：
    话题 /imu/data      sensor_msgs/Imu
    坐标系 imu_link     （URDF：base_link -> imu_link，z=+0.06025）
    频率 100 Hz         （规格书要求 100–200 Hz）

三种运行模式：
    --protocol wit        真实串口 + 候选协议 A（默认）
    --protocol synthetic  不开串口，按固定频率发布合成数据（无硬件自检）

用法：
    ros2 run <pkg> imu_driver                       # /dev/imu, 115200, wit
    ros2 run <pkg> imu_driver --ros-args -p port:=/dev/ttyUSB0
    python3 imu_driver.py --ros-args -p protocol:=synthetic

退出码：0 正常退出；2 前置条件不满足（串口打不开 / 缺 pyserial）。
"""

import math
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover - 环境问题
    serial = None

FRAME_HEADER = 0x55
FRAME_LEN = 11
FRAME_ACC = 0x51
FRAME_GYRO = 0x52
FRAME_ANGLE = 0x53

# WIT 标准量程（若 H30 mini 手册不同，改这三个常量）
ACC_RANGE_G = 16.0
GYRO_RANGE_DPS = 2000.0
ANGLE_RANGE_DEG = 180.0

GRAVITY = 9.80665


def _int16_le(buf, index):
    value = buf[index] | (buf[index + 1] << 8)
    return value - 65536 if value >= 32768 else value


class WitFrameParser:
    """候选协议 A：0x55 帧头，11 字节，和校验 = 前 10 字节之和 & 0xFF。"""

    def __init__(self, logger):
        self._logger = logger
        self._buf = bytearray()
        self.acc = (0.0, 0.0, 0.0)       # m/s^2
        self.gyro = (0.0, 0.0, 0.0)      # rad/s
        self.angle = (0.0, 0.0, 0.0)     # rad (roll, pitch, yaw)
        self.frames = 0
        self.checksum_errors = 0
        self.unknown_frames = 0

    def feed(self, data):
        """喂入串口字节；解析到 0x53 角度帧时返回 True（表示一套完整样本）。"""
        self._buf.extend(data)
        ready = False
        while len(self._buf) >= FRAME_LEN:
            if self._buf[0] != FRAME_HEADER:
                # 丢到下一个帧头，避免错位后一直解不出帧
                next_header = self._buf.find(FRAME_HEADER, 1)
                if next_header < 0:
                    self._buf.clear()
                    break
                del self._buf[:next_header]
                continue

            frame = self._buf[:FRAME_LEN]
            if (sum(frame[:10]) & 0xFF) != frame[10]:
                self.checksum_errors += 1
                del self._buf[0]
                continue

            frame_type = frame[1]
            self.frames += 1
            if frame_type == FRAME_ACC:
                scale = ACC_RANGE_G * GRAVITY / 32768.0
                self.acc = (
                    _int16_le(frame, 2) * scale,
                    _int16_le(frame, 4) * scale,
                    _int16_le(frame, 6) * scale,
                )
            elif frame_type == FRAME_GYRO:
                scale = GYRO_RANGE_DPS * math.pi / 180.0 / 32768.0
                self.gyro = (
                    _int16_le(frame, 2) * scale,
                    _int16_le(frame, 4) * scale,
                    _int16_le(frame, 6) * scale,
                )
            elif frame_type == FRAME_ANGLE:
                scale = ANGLE_RANGE_DEG * math.pi / 180.0 / 32768.0
                self.angle = (
                    _int16_le(frame, 2) * scale,
                    _int16_le(frame, 4) * scale,
                    _int16_le(frame, 6) * scale,
                )
                ready = True
            else:
                self.unknown_frames += 1

            del self._buf[:FRAME_LEN]
        return ready


def rpy_to_quaternion(roll, pitch, yaw):
    """ZYX 顺序，与 ROS REP-103 一致。"""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class ImuDriver(Node):
    def __init__(self):
        super().__init__("imu_driver")

        self.declare_parameter("port", "/dev/imu")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("protocol", "wit")          # wit | synthetic
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("topic", "imu/data")
        self.declare_parameter("publish_rate", 100.0)
        self.declare_parameter("serial_timeout", 0.1)
        # 协方差是占位值：上实车后用 diffbot_calib imu_static 实测噪声回填
        self.declare_parameter("orientation_stddev", 0.10)   # rad
        self.declare_parameter("gyro_stddev", 0.01)          # rad/s
        self.declare_parameter("accel_stddev", 0.20)         # m/s^2

        self.port = self.get_parameter("port").value
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.protocol = str(self.get_parameter("protocol").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.serial_timeout = float(self.get_parameter("serial_timeout").value)

        if self.protocol not in ("wit", "synthetic"):
            self.get_logger().error(
                "protocol 只能是 wit 或 synthetic，收到：%s" % self.protocol)
            raise SystemExit(2)

        self._pub = self.create_publisher(Imu, str(self.get_parameter("topic").value), 10)
        self._parser = WitFrameParser(self.get_logger())
        self._serial = None
        self._fatal = None
        self._last_frame_wall = None
        self._last_pub_wall = None
        self._pub_count = 0
        self._warned_silent = False
        self._lock = threading.Lock()

        if self.protocol == "wit":
            self._open_serial()
            self._reader = threading.Thread(target=self._read_loop, daemon=True)
            self._reader.start()

        self._timer = self.create_timer(1.0 / self.publish_rate, self._publish_cb)
        self._stats_timer = self.create_timer(5.0, self._stats_cb)

        self.get_logger().info(
            "imu_driver 已启动：protocol=%s port=%s baud=%d frame_id=%s rate=%.0f Hz"
            % (self.protocol, self.port, self.baudrate, self.frame_id, self.publish_rate))
        if self.protocol == "wit":
            self.get_logger().warn(
                "协议 A（0x55/11 字节）尚未与 H30 mini 厂家资料核对；"
                "波特率与帧格式以手册为准，串口无数据时不会伪造 /imu/data。")

    # ---------------------------------------------------------------- 串口
    def _open_serial(self):
        if serial is None:
            self.get_logger().error("缺少 pyserial（python3-serial），无法打开串口")
            raise SystemExit(2)
        try:
            self._serial = serial.Serial(
                self.port, self.baudrate, timeout=self.serial_timeout)
        except (OSError, serial.SerialException) as exc:
            self.get_logger().error("串口打开失败：%s -> %s" % (self.port, exc))
            raise SystemExit(2)
        self.get_logger().info("串口已打开：%s @ %d" % (self.port, self.baudrate))

    def _read_loop(self):
        while rclpy.ok() and self._fatal is None:
            try:
                data = self._serial.read(128)
            except (OSError, serial.SerialException) as exc:
                self._fatal = "串口读失败：%s" % exc
                break
            if not data:
                continue
            with self._lock:
                ready = self._parser.feed(data)
            if ready:
                self._last_frame_wall = self.get_clock().now()

    # ---------------------------------------------------------------- 发布
    def _sample(self):
        if self.protocol == "synthetic":
            return {
                "acc": (0.0, 0.0, GRAVITY),
                "gyro": (0.0, 0.0, 0.0),
                "angle": (0.0, 0.0, 0.0),
            }
        with self._lock:
            return {
                "acc": self._parser.acc,
                "gyro": self._parser.gyro,
                "angle": self._parser.angle,
            }

    def _publish_cb(self):
        if self._fatal is not None:
            self.get_logger().error(self._fatal)
            raise SystemExit(2)

        if self.protocol == "wit":
            if self._last_frame_wall is None:
                if not self._warned_silent:
                    self.get_logger().warn("尚未收到任何完整帧，/imu/data 暂不发布")
                    self._warned_silent = True
                return
            age = (self.get_clock().now() - self._last_frame_wall).nanoseconds * 1e-9
            if age > 1.0:
                if not self._warned_silent:
                    self.get_logger().error("超过 1 s 没有新帧，停止发布 /imu/data")
                    self._warned_silent = True
                return
            self._warned_silent = False

        sample = self._sample()
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        qx, qy, qz, qw = rpy_to_quaternion(*sample["angle"])
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw

        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = sample["gyro"]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = sample["acc"]

        o = float(self.get_parameter("orientation_stddev").value) ** 2
        g = float(self.get_parameter("gyro_stddev").value) ** 2
        a = float(self.get_parameter("accel_stddev").value) ** 2
        msg.orientation_covariance = [o, 0.0, 0.0, 0.0, o, 0.0, 0.0, 0.0, o]
        msg.angular_velocity_covariance = [g, 0.0, 0.0, 0.0, g, 0.0, 0.0, 0.0, g]
        msg.linear_acceleration_covariance = [a, 0.0, 0.0, 0.0, a, 0.0, 0.0, 0.0, a]

        self._pub.publish(msg)
        self._pub_count += 1
        self._last_pub_wall = self.get_clock().now()

    def _stats_cb(self):
        if self.protocol == "synthetic":
            self.get_logger().info("synthetic：已发布 %d 帧（%.0f Hz 定时器）"
                                   % (self._pub_count, self.publish_rate))
            return
        with self._lock:
            frames = self._parser.frames
            bad = self._parser.checksum_errors
            unknown = self._parser.unknown_frames
        self.get_logger().info(
            "统计：解析帧=%d，校验错=%d，未知类型=%d，已发布=%d"
            % (frames, bad, unknown, self._pub_count))

    def destroy_node(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:  # noqa: BLE001 - 关闭失败不影响退出
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ImuDriver()
        rclpy.spin(node)
    except SystemExit as exc:
        return int(exc.code or 0)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
