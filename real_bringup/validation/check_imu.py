#!/usr/bin/env python3
"""无硬件验证 imu_driver：①合成模式空跑；②pty 虚拟串口 + 协议 A 假帧。

判据（任一不满足即 FAIL）：
  * /imu/data 接收频率 80–120 Hz（发布端是 100 Hz 定时器）
  * header.frame_id == imu_link
  * 发布者数量 == 1（不重复发布）
  * 合成模式：acc.z≈9.80665，gyro.z≈0
  * 串口模式：gyro.z≈0.5 rad/s，acc.z≈9.81，四元数 w≈1（yaw=0）

注意：串口模式验证的是"解析器 + pyserial + pty 链路"，
      协议 A 本身尚未与 H30 mini 厂家资料核对，见 imu/README.md。

用法：
    python3 check_imu.py --json-out results/imu.json
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DRIVER = os.path.join(BASE, "imu", "imu_driver.py")
BRIDGE = os.path.join(BASE, "validation", "pty_bridge.py")
FAKE = os.path.join(BASE, "validation", "fake_imu_serial.py")

DOMAIN = "47"
FRAME_ID = "imu_link"
TOPIC = "/imu/data"


def base_env(out_dir):
    env = dict(os.environ)
    env.update({
        "ROS_DOMAIN_ID": DOMAIN,
        "ROS_LOCALHOST_ONLY": "1",
        "RMW_IMPLEMENTATION": env.get("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        "ROS_LOG_DIR": env.get("ROS_LOG_DIR", os.path.join(out_dir, "roslog")),
        "PYTHONUNBUFFERED": "1",
    })
    os.makedirs(env["ROS_LOG_DIR"], exist_ok=True)
    return env


def start(cmd, log_path, env):
    log = open(log_path, "wb")
    proc = subprocess.Popen(
        cmd, stdout=log, stderr=subprocess.STDOUT, env=env,
        start_new_session=True)
    return proc, log


def stop(proc, log):
    if proc is None:
        return
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=3)
    try:
        log.close()
    except Exception:  # noqa: BLE001
        pass


def read_tail(path, lines=8):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return "".join(f.readlines()[-lines:]).strip()
    except OSError:
        return ""


class Collector:
    def __init__(self):
        import rclpy
        from sensor_msgs.msg import Imu
        self.rclpy = rclpy
        self.node = rclpy.create_node("check_imu_subscriber")
        self.node.set_parameters([
            rclpy.parameter.Parameter("use_sim_time", value=False)])
        self.msgs = []
        self.msg_type = Imu
        self.sub = self.node.create_subscription(
            Imu, TOPIC, self._cb, 100)

    def _cb(self, msg):
        self.msgs.append((time.monotonic(), msg))

    def wait_first(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.msgs:
                return True
        return False

    def collect(self, duration):
        self.msgs.clear()
        start = time.monotonic()
        while time.monotonic() - start < duration:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        elapsed = max(time.monotonic() - start, 1e-6)
        stamps, msgs = zip(*self.msgs) if self.msgs else ((), ())
        hz = len(self.msgs) / elapsed
        last = self.msgs[-1][1] if self.msgs else None
        publishers = self.node.count_publishers(TOPIC)
        return {
            "received": len(self.msgs),
            "elapsed_s": round(elapsed, 3),
            "hz": round(hz, 2),
            "publishers": publishers,
            "frame_id": last.header.frame_id if last else None,
            "gyro_z": round(last.angular_velocity.z, 5) if last else None,
            "acc_z": round(last.linear_acceleration.z, 5) if last else None,
            "quat_w": round(last.orientation.w, 5) if last else None,
            "stamp_sec": (last.header.stamp.sec + last.header.stamp.nanosec * 1e-9)
            if last else None,
            "wall_sec": round(time.time(), 3),
        }

    def destroy(self):
        self.node.destroy_node()


def judge(phase, data, expect_gyro, expect_acc, out_dir):
    checks = []
    checks.append(("频率 80–120 Hz", 80.0 <= data["hz"] <= 120.0, data["hz"]))
    checks.append(("frame_id == imu_link", data["frame_id"] == FRAME_ID, data["frame_id"]))
    checks.append(("发布者数量 == 1", data["publishers"] == 1, data["publishers"]))
    checks.append(("gyro.z ≈ %.2f" % expect_gyro,
                   data["gyro_z"] is not None and abs(data["gyro_z"] - expect_gyro) <= 0.05,
                   data["gyro_z"]))
    checks.append(("acc.z ≈ %.2f" % expect_acc,
                   data["acc_z"] is not None and abs(data["acc_z"] - expect_acc) <= 0.2,
                   data["acc_z"]))
    checks.append(("四元数 w ≈ 1", data["quat_w"] is not None and abs(data["quat_w"] - 1.0) <= 0.02,
                   data["quat_w"]))
    ok = all(item[1] for item in checks)
    print("[%s] %s" % (phase, "PASS" if ok else "FAIL"))
    for name, passed, value in checks:
        print("    %-22s %s  (实测 %s)" % (name, "ok" if passed else "FAIL", value))
    return {
        "phase": phase,
        "pass": ok,
        "data": data,
        "checks": [{"name": n, "pass": p, "value": v} for n, p, v in checks],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json-out", default="")
    args = parser.parse_args()

    out_dir = os.path.dirname(os.path.abspath(args.json_out)) if args.json_out else tempfile.mkdtemp(prefix="imu_check_")
    os.makedirs(out_dir, exist_ok=True)
    env = base_env(out_dir)

    # 本进程也必须用同一 ROS 域，否则订阅不到子进程
    os.environ.update({k: env[k] for k in
                       ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
                        "RMW_IMPLEMENTATION", "ROS_LOG_DIR")})

    import rclpy
    rclpy.init()
    collector = Collector()
    phases = []
    procs = []

    try:
        # ---------------- 阶段 A：合成模式 ----------------
        log_a = os.path.join(out_dir, "imu_synthetic.log")
        proc_a, fh_a = start(
            [sys.executable, DRIVER, "--ros-args",
             "-p", "protocol:=synthetic", "-p", "publish_rate:=100.0"],
            log_a, env)
        procs.append((proc_a, fh_a))
        if not collector.wait_first(8.0):
            data_a = {"received": 0, "elapsed_s": 0, "hz": 0.0, "publishers": 0,
                      "frame_id": None, "gyro_z": None, "acc_z": None,
                      "quat_w": None, "stamp_sec": None, "wall_sec": round(time.time(), 3)}
        else:
            data_a = collector.collect(3.0)
        alive_a = proc_a.poll() is None
        phases.append(judge("synthetic", data_a, 0.0, 9.80665, out_dir))
        phases[-1]["driver_alive"] = alive_a
        phases[-1]["log_tail"] = read_tail(log_a)
        if not alive_a:
            phases[-1]["pass"] = False
            print("[synthetic] FAIL：driver 提前退出")

        stop(proc_a, fh_a)
        time.sleep(0.5)

        # ---------------- 阶段 B：pty + 协议 A ----------------
        tmp = tempfile.mkdtemp(prefix="imu_pty_")
        link_fw = os.path.join(tmp, "fw")
        link_pc = os.path.join(tmp, "pc")
        log_bridge = os.path.join(out_dir, "pty_bridge.log")
        bridge, fh_bridge = start(
            [sys.executable, BRIDGE, "--link-a", link_fw, "--link-b", link_pc],
            log_bridge, env)
        procs.append((bridge, fh_bridge))
        deadline = time.monotonic() + 5.0
        while not (os.path.exists(link_fw) and os.path.exists(link_pc)):
            if time.monotonic() > deadline:
                break
            time.sleep(0.05)

        log_fake = os.path.join(out_dir, "fake_imu_serial.log")
        fake, fh_fake = start(
            [sys.executable, FAKE, "--port", link_fw,
             "--rate", "100", "--duration", "30",
             "--gyro-z", "0.5", "--acc-z", "9.80665"],
            log_fake, env)
        procs.append((fake, fh_fake))

        log_b = os.path.join(out_dir, "imu_wit.log")
        proc_b, fh_b = start(
            [sys.executable, DRIVER, "--ros-args",
             "-p", "protocol:=wit", "-p", "port:=" + link_pc,
             "-p", "baudrate:=115200", "-p", "publish_rate:=100.0"],
            log_b, env)
        procs.append((proc_b, fh_b))

        if not collector.wait_first(10.0):
            data_b = {"received": 0, "elapsed_s": 0, "hz": 0.0, "publishers": 0,
                      "frame_id": None, "gyro_z": None, "acc_z": None,
                      "quat_w": None, "stamp_sec": None, "wall_sec": round(time.time(), 3)}
        else:
            data_b = collector.collect(3.0)
        alive_b = proc_b.poll() is None
        phases.append(judge("wit-over-pty", data_b, 0.5, 9.80665, out_dir))
        phases[-1]["driver_alive"] = alive_b
        phases[-1]["log_tail"] = read_tail(log_b)
        phases[-1]["socat_substitute"] = "pty_bridge.py（本机无 socat）"
        if not alive_b:
            phases[-1]["pass"] = False
            print("[wit-over-pty] FAIL：driver 提前退出")
    finally:
        for proc, fh in reversed(procs):
            stop(proc, fh)
        collector.destroy()
        rclpy.shutdown()

    result = {
        "topic": TOPIC,
        "ros_domain_id": DOMAIN,
        "phases": phases,
        "pass": all(p["pass"] for p in phases),
    }
    if args.json_out:
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    print("OVERALL %s" % ("PASS" if result["pass"] else "FAIL"))
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
