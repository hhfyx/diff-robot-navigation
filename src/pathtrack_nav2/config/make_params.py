#!/usr/bin/env python3
"""从仓库 nav2_params.yaml 生成实验叠加参数（仓库文件只读，不修改）。

产物：
  config/nav2_pathtrack.yaml  纯跟踪 + B 样条平滑 + 自带平滑行为树（完整链路）
  config/nav2_pp_raw.yaml     纯跟踪 + 默认行为树（不平滑，隔离控制器影响）
基线组直接使用仓库原 nav2_params.yaml，不做任何改写。
"""
import copy
import os

import yaml

ROOT = "/home/hhf/bishe/2026-12-15/nav2_pathtrack"
REPO_PARAMS = ("/home/hhf/bishe/diff-robot-navigation/src/diffbot_nav/"
               "config/nav2_params.yaml")
BT_TREE = os.path.join(ROOT, "ws/src/pathtrack_nav2/behavior_trees",
                       "navigate_to_pose_pathtrack.xml")
DEFAULT_BT = ("/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/"
              "navigate_to_pose_w_replanning_and_recovery.xml")

PP_PARAMS = {
    "plugin": "pathtrack_nav2::PurePursuitController",
    "desired_linear_vel": 0.25,
    "lookahead_base": 0.30,
    "lookahead_gain": 1.20,
    "lookahead_min": 0.30,
    "lookahead_max": 0.90,
    "curvature_gain": 0.60,
    "max_curvature": 4.0,
    "max_lateral_accel": 0.60,
    "max_yaw_rate": 1.20,
    "max_accel": 0.40,
    "max_decel": 0.50,
    "control_period": 0.05,
    "rotate_to_heading_min_angle": 0.785,
    "rotate_to_heading_angular_vel": 0.50,
    "goal_align_dist": 0.06,
    "goal_align_yaw_tol": 0.0436,
    "goal_align_angular_vel": 0.35,
    "slow_down_distance": 0.25,
    "min_speed": 0.04,
    "blocked_cost": 253,
}

SMOOTHER_PARAMS = {
    "plugin": "pathtrack_nav2::BSplineSmoother",
    "max_curvature": 4.0,
    "max_deviation": 0.08,
    "dense_step": 0.01,
    "min_node_spacing": 0.50,
    "control_step": 0.40,
    "endpoint_weight": 30.0,
    "visible_step": 0.01,
    "blocked_cost": 253,
    "min_length": 0.50,
    "lambda_candidates": [0.0, 1.0e-6, 1.0e-5, 1.0e-4, 3.0e-4, 1.0e-3,
                          3.0e-3, 1.0e-2],
}


def build(bt_xml, with_smoother):
    with open(REPO_PARAMS, encoding="utf-8") as f:
        params = yaml.safe_load(f)
    out = copy.deepcopy(params)
    cs = out["controller_server"]["ros__parameters"]
    cs["FollowPath"] = copy.deepcopy(PP_PARAMS)
    if with_smoother:
        ss = out["smoother_server"]["ros__parameters"]
        ss["smoother_plugins"] = ["bspline_smoother"]
        ss["bspline_smoother"] = copy.deepcopy(SMOOTHER_PARAMS)
    out["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = bt_xml
    return out


def main():
    os.makedirs(os.path.join(ROOT, "config"), exist_ok=True)
    variants = {
        "nav2_pathtrack.yaml": (BT_TREE, True),
        "nav2_pp_raw.yaml": (DEFAULT_BT, False),
    }
    for name, (bt, smooth) in variants.items():
        data = build(bt, smooth)
        path = os.path.join(ROOT, "config", name)
        with open(path, "w", encoding="utf-8") as f:
            f.write("# 由 config/make_params.py 从仓库 nav2_params.yaml 生成，"
                    "仓库文件未被修改\n")
            f.write("# 行为树: %s\n" % bt)
            yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True,
                           default_flow_style=False)
        print("写入", path)
    print("基线组使用仓库原参数: %s" % REPO_PARAMS)


if __name__ == "__main__":
    main()
