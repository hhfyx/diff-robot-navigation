#!/usr/bin/env python3
"""按航点驱动机器人（用于 Cartographer 建图截图）。

订阅 /odometry/filtered 取位姿，订阅 /scan 做前向激光保护（前方 0.45 m 内停车转向），
发布 /cmd_vel；到点后切换下一个航点。
用法:
    python3 drive_route.py --route "0,0 -3,0 -3,3.5 0,3.5 0,-3 -3,-3 0,0"
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Driver(Node):
    def __init__(self, route, speed=0.35):
        super().__init__("fig_route_driver")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.route = route
        self.idx = 0
        self.speed = speed
        self.pose = None
        self.done = False
        self.front = float("inf")
        self.left = float("inf")
        self.right = float("inf")
        self.create_subscription(Odometry, "/odometry/filtered", self.cb, 20)
        self.create_subscription(LaserScan, "/scan", self.scan_cb,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info("route=%s" % route)

    def scan_cb(self, msg):
        # 按角度分前/左/右三扇区取最近距离
        front = left = right = float("inf")
        a = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and r > 0.02:
                if abs(a) < 0.45:
                    front = min(front, r)
                elif 0.45 <= a < 1.3:
                    left = min(left, r)
                elif -1.3 < a <= -0.45:
                    right = min(right, r)
            a += msg.angle_increment
        self.front, self.left, self.right = front, left, right


    def cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def tick(self):
        if self.done:
            return
        cmd = Twist()
        if self.pose is None:
            self.pub.publish(cmd)
            return
        x, y, yaw = self.pose
        if self.idx >= len(self.route):
            self.pub.publish(cmd)
            self.done = True
            self.get_logger().info("route finished")
            return
        tx, ty = self.route[self.idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < 0.25:
            self.idx += 1
            self.get_logger().info("waypoint %d reached" % self.idx)
            return
        err = math.atan2(dy, dx) - yaw
        err = math.atan2(math.sin(err), math.cos(err))

        # 激光保护：前方过近先原地转向，远离后再走
        if self.front < 0.45:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.8 if self.left >= self.right else -0.8
            self.pub.publish(cmd)
            return
        slow = 1.0 if self.front > 0.9 else (self.front - 0.45) / 0.45

        cmd.linear.x = self.speed * max(0.0, 1.0 - abs(err) / 1.2) * slow
        cmd.angular.z = max(-0.9, min(0.9, 1.6 * err))
        self.pub.publish(cmd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", required=True,
                    help="航点字符串，形如 \"0,0 -3,0\"")
    ap.add_argument("--speed", type=float, default=0.35)
    args = ap.parse_args()
    route = [tuple(float(v) for v in p.split(","))
             for p in args.route.split()]
    rclpy.init()
    node = Driver(route, args.speed)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
