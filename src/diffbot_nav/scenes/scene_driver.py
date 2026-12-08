#!/usr/bin/env python3
"""家具挪位执行器：按 geometry.json 的 event_t / moved 调用 set_entity_state。

用法:
    python3 scene_driver.py --scene restaurant
时序以本节点首次收到 /model_states 的仿真时刻为 0 点。
"""
import argparse
import json
import os
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from rclpy.node import Node


class SceneDriver(Node):
    def __init__(self, geo_path):
        super().__init__("scene_furniture_driver")
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        with open(geo_path, encoding="utf-8") as f:
            geo = json.load(f)
        self.items = []
        for f in geo.get("dynamic_furniture", []):
            self.items.append({
                "name": f["name"],
                "xy": f["moved"],
                "t": float(f.get("event_t", 0.0)),
                "done": False,
            })
        self.pose = {}
        self.t0 = None
        self.cli = None
        for name in ("/gazebo/set_entity_state", "/set_entity_state"):
            c = self.create_client(SetEntityState, name)
            if c.wait_for_service(timeout_sec=5.0):
                self.cli = c
                self.get_logger().info("使用服务 %s" % name)
                break
        if self.cli is None:
            raise RuntimeError("找不到 set_entity_state 服务")
        self.create_subscription(ModelStates, "/model_states", self.cb, 10)
        self.create_timer(0.2, self.tick)
        self.get_logger().info("预约 %d 次家具挪位: %s" % (
            len(self.items),
            ", ".join("%s@%.0fs" % (i["name"], i["t"]) for i in self.items)))

    def cb(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None and now > 0:
            self.t0 = now
        for n, p in zip(msg.name, msg.pose):
            self.pose[n] = (p.position.z, p.orientation.x, p.orientation.y,
                            p.orientation.z, p.orientation.w)

    def tick(self):
        if self.t0 is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        for it in self.items:
            if it["done"] or now < it["t"]:
                continue
            cur = self.pose.get(it["name"])
            if cur is None:
                continue
            req = SetEntityState.Request()
            req.state.name = it["name"]
            req.state.pose.position.x = float(it["xy"][0])
            req.state.pose.position.y = float(it["xy"][1])
            req.state.pose.position.z = float(cur[0])
            req.state.pose.orientation.x = float(cur[1])
            req.state.pose.orientation.y = float(cur[2])
            req.state.pose.orientation.z = float(cur[3])
            req.state.pose.orientation.w = float(cur[4])
            self.cli.call_async(req)
            it["done"] = True
            self.get_logger().info("t=%.0fs 挪动 %s -> (%.2f, %.2f)" % (
                now, it["name"], it["xy"][0], it["xy"][1]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--geo", default="")
    a = ap.parse_args()
    geo = a.geo or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                a.scene, "geometry.json")
    rclpy.init()
    node = SceneDriver(geo)
    try:
        rclpy.spin(node)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
