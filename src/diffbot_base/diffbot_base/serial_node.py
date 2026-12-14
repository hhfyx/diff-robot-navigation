#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""diffbot_base：两轮差速底盘实车串口节点。

链路：
    /cmd_vel --(20 Hz)--> "V <v> <w>\\r\\n" --> STM32 固件
    STM32 固件 --(50 Hz "T,...")--> 本节点 --> /wheel/odom + /joint_states

设计要点：
  1. 机械参数（轮距/轮半径/CPR/符号）全部来自 YAML，改标定值不用改代码。
  2. 命令按 20 Hz 持续下发，满足固件“500 ms 无 V 即停车”的断链保护；
     /cmd_vel 超时后不是停发，而是继续发 "V 0 0"，让链路保持但不运动。
  3. 退出（Ctrl-C / 异常）时发 "S" 让固件立即停车。
  4. 里程计只用 tick 差分 + 标定参数计算，不使用固件上报的 vL/vR
     （固件那组速度依赖未标定的 board.h 常数）。
  5. publish_tf 默认 false：实车由 EKF 独占发布 odom -> base_footprint。
     首次没有 EKF 的联调可临时设为 true，接 EKF 前必须改回 false。

方向约定：
    固件 V 指令是车体速度，左右轮解算在固件内部完成，本节点不对 cmd_vel 做单轮取反。
    若实车前进时某轮 tick 减小，只改 YAML 的 left_tick_sign / right_tick_sign。
"""

import math
import sys
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from diffbot_base.telemetry import DifferentialOdometry, parse_telemetry


class DiffBotBase(Node):
    def __init__(self):
        super().__init__("diffbot_base")

        self._declare_parameters()
        self._load_parameters()

        self._odom = DifferentialOdometry(
            wheel_separation=self.wheel_separation,
            wheel_radius=self.wheel_radius,
            counts_per_rev=self.counts_per_rev,
            left_tick_sign=self.left_tick_sign,
            right_tick_sign=self.right_tick_sign,
        )

        self._cmd_msg = Twist()
        self._cmd_stamp = 0.0
        self._cmd_lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._stop_event = threading.Event()

        self._last_ms = None
        self._last_frame_wall = None
        self._last_telemetry_wall = None
        self._serial_error = None
        self._joint_pos = [0.0, 0.0]
        self._start_wall = time.monotonic()

        self._odom_pub = self.create_publisher(Odometry, "wheel/odom", 10)
        self._joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self._cmd_sub = self.create_subscription(
            Twist, "cmd_vel", self._on_cmd_vel, 10
        )
        self._tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self._open_serial()

        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

        self._cmd_timer = self.create_timer(1.0 / self.command_rate, self._cmd_timer_cb)
        self._watchdog_timer = self.create_timer(0.5, self._watchdog_cb)

        self.get_logger().info(
            "diffbot_base 已启动：%s @ %d，b=%.4f m，r=%.4f m，CPR=%.1f，"
            "tick_sign=(L%.0f,R%.0f)，publish_tf=%s"
            % (
                self.port,
                self.baudrate,
                self.wheel_separation,
                self.wheel_radius,
                self.counts_per_rev,
                self.left_tick_sign,
                self.right_tick_sign,
                str(self.publish_tf),
            )
        )

    # ------------------------------------------------------------------ 参数
    def _declare_parameters(self) -> None:
        self.declare_parameter("port", "/dev/diffbot")
        self.declare_parameter("baudrate", 115200)
        # 机械标定参数不设代码默认值，必须来自 YAML，避免标定后漏改
        double_desc = ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE)
        for name in (
            "wheel_separation",
            "wheel_radius",
            "counts_per_rev",
            "left_tick_sign",
            "right_tick_sign",
        ):
            self.declare_parameter(name, descriptor=double_desc)
        self.declare_parameter("left_wheel_joint", "left_wheel_joint")
        self.declare_parameter("right_wheel_joint", "right_wheel_joint")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("publish_tf", False)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("telemetry_timeout", 1.0)
        self.declare_parameter("max_linear", 0.4)
        self.declare_parameter("max_angular", 1.5)
        self.declare_parameter("command_rate", 20.0)
        self.declare_parameter(
            "pose_covariance_diagonal", [0.001, 0.001, 0.0, 0.0, 0.0, 0.01]
        )
        self.declare_parameter(
            "twist_covariance_diagonal", [0.001, 0.0, 0.0, 0.0, 0.0, 0.01]
        )

    def _load_parameters(self) -> None:
        self.port = str(self.get_parameter("port").value)
        self.baudrate = int(self.get_parameter("baudrate").value)
        self.wheel_separation = self._required_float("wheel_separation")
        self.wheel_radius = self._required_float("wheel_radius")
        self.counts_per_rev = self._required_float("counts_per_rev")
        self.left_tick_sign = self._required_float("left_tick_sign")
        self.right_tick_sign = self._required_float("right_tick_sign")
        self.left_joint = str(self.get_parameter("left_wheel_joint").value)
        self.right_joint = str(self.get_parameter("right_wheel_joint").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.telemetry_timeout = float(self.get_parameter("telemetry_timeout").value)
        self.max_linear = float(self.get_parameter("max_linear").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.command_rate = float(self.get_parameter("command_rate").value)
        if self.command_rate <= 0.0:
            raise ValueError("command_rate 必须 > 0（固件要求 >= 10 Hz）")

        self.pose_cov = [float(v) for v in self.get_parameter(
            "pose_covariance_diagonal").value]
        self.twist_cov = [float(v) for v in self.get_parameter(
            "twist_covariance_diagonal").value]
        if len(self.pose_cov) != 6 or len(self.twist_cov) != 6:
            raise ValueError("协方差对角线必须是 6 个数")

    def _required_float(self, name: str) -> float:
        value = self.get_parameter(name).value
        if value is None:
            raise ValueError(
                "参数 %s 未设置，请在 config/diffbot_base.yaml 中填写" % name
            )
        return float(value)

    # ------------------------------------------------------------------ 串口
    def _open_serial(self) -> None:
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.05,
                write_timeout=0.2,
            )
        except Exception as exc:  # serial.SerialException / OSError
            raise RuntimeError("无法打开串口 %s: %s" % (self.port, exc)) from exc

        if not self._serial.is_open:
            raise RuntimeError("串口 %s 未打开" % self.port)

    def _write_line(self, text: str) -> None:
        if self._serial is None or not self._serial.is_open:
            return
        try:
            with self._write_lock:
                self._serial.write((text + "\r\n").encode("ascii"))
        except Exception as exc:  # 串口掉线不阻塞控制，交给看门狗报错
            self._serial_error = str(exc)
            self.get_logger().error(
                "串口写入失败：%s" % exc, throttle_duration_sec=2.0
            )

    # ------------------------------------------------------------------ 回调
    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._cmd_lock:
            self._cmd_msg = msg
            self._cmd_stamp = time.monotonic()

    def _cmd_timer_cb(self) -> None:
        with self._cmd_lock:
            msg = self._cmd_msg
            stamp = self._cmd_stamp

        stale = (time.monotonic() - stamp) > self.cmd_timeout
        if stale:
            v = 0.0
            w = 0.0
        else:
            v = float(msg.linear.x)
            w = float(msg.angular.z)
            v = max(-self.max_linear, min(self.max_linear, v))
            w = max(-self.max_angular, min(self.max_angular, w))

        self._write_line("V %.3f %.3f" % (v, w))

    def _watchdog_cb(self) -> None:
        if self._serial_error:
            self.get_logger().error(
                "串口异常：%s" % self._serial_error, throttle_duration_sec=5.0
            )

        if self._last_telemetry_wall is None:
            self.get_logger().warn(
                "尚未收到 T 遥测帧，检查波特率/接线/固件是否运行",
                throttle_duration_sec=2.0,
            )
            return

        silence = time.monotonic() - self._last_telemetry_wall
        if silence > self.telemetry_timeout:
            self.get_logger().error(
                "%.1f s 未收到遥测，底盘链路可能断开" % silence,
                throttle_duration_sec=2.0,
            )

    # ------------------------------------------------------------------ 读线程
    def _read_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                raw = self._serial.readline()
            except Exception as exc:
                if not self._stop_event.is_set():
                    self._serial_error = str(exc)
                break

            if not raw:
                continue

            line = raw.decode("ascii", errors="ignore").strip()
            tm = parse_telemetry(line)
            if tm is None:
                continue

            wall_now = time.monotonic()
            self._last_telemetry_wall = wall_now
            if tm.lost and wall_now - self._start_wall > 1.0:
                self.get_logger().warn(
                    "固件报 link_lost=1（500 ms 未收到 V，已自动停车）",
                    throttle_duration_sec=2.0,
                )

            dt = self._compute_dt(tm.ms, wall_now)
            step = self._odom.update(tm.ticks_left, tm.ticks_right, dt)

            stamp = self.get_clock().now().to_msg()
            self._publish_odom(stamp, step)
            self._publish_joints(stamp, step, dt)

            if self._tf_broadcaster is not None:
                self._publish_tf(stamp)

    def _compute_dt(self, ms: int, wall_now: float) -> float:
        dt = 0.0
        if self._last_ms is not None:
            delta_ms = (int(ms) - int(self._last_ms)) & 0x7FFFFFFF
            if 0 < delta_ms <= 1000:
                dt = delta_ms / 1000.0
        self._last_ms = int(ms)

        if dt <= 0.0 and self._last_frame_wall is not None:
            fallback = wall_now - self._last_frame_wall
            if 0.0 < fallback <= 1.0:
                dt = fallback
        self._last_frame_wall = wall_now
        return dt

    # ------------------------------------------------------------------ 发布
    def _publish_odom(self, stamp, step) -> None:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame

        msg.pose.pose.position.x = self._odom.x
        msg.pose.pose.position.y = self._odom.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = self._yaw_quaternion(self._odom.yaw)

        msg.twist.twist.linear.x = step.v_mps
        msg.twist.twist.angular.z = step.w_radps

        msg.pose.covariance = self._covariance(self.pose_cov)
        msg.twist.covariance = self._covariance(self.twist_cov)
        self._odom_pub.publish(msg)

    def _publish_joints(self, stamp, step, dt: float) -> None:
        msg = JointState()
        msg.header.stamp = stamp
        msg.name = [self.left_joint, self.right_joint]

        # 用 int32 增量累加角度，避免固件 tick 回绕时关节位置跳变
        dpos_l = step.d_left_m / self.wheel_radius
        dpos_r = step.d_right_m / self.wheel_radius
        self._joint_pos[0] += dpos_l
        self._joint_pos[1] += dpos_r
        msg.position = list(self._joint_pos)

        if dt > 0.0:
            msg.velocity = [dpos_l / dt, dpos_r / dt]
        else:
            msg.velocity = [0.0, 0.0]
        self._joint_pub.publish(msg)

    @staticmethod
    def _yaw_quaternion(yaw: float) -> Quaternion:
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw * 0.5)
        q.w = math.cos(yaw * 0.5)
        return q

    def _publish_tf(self, stamp) -> None:
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self._odom.x
        tf.transform.translation.y = self._odom.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation = self._yaw_quaternion(self._odom.yaw)
        self._tf_broadcaster.sendTransform(tf)

    @staticmethod
    def _covariance(diagonal):
        cov = [0.0] * 36
        for i, value in enumerate(diagonal):
            cov[i * 7] = value
        return cov

    # ------------------------------------------------------------------ 退出
    def shutdown(self) -> None:
        self._stop_event.set()
        if self._serial is not None and self._serial.is_open:
            try:
                with self._write_lock:
                    self._serial.write(b"S\r\n")
                    self._serial.flush()
            except Exception:
                pass
            try:
                self._serial.close()
            except Exception:
                pass
        if self._reader.is_alive():
            self._reader.join(timeout=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DiffBotBase()
    except Exception as exc:
        print("[diffbot_base] 启动失败：%s" % exc, file=sys.stderr)
        if rclpy.ok():
            rclpy.shutdown()
        return 2

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
