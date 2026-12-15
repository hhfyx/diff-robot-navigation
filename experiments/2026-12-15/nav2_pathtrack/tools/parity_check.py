#!/usr/bin/env python3
"""C++ 插件与仓库 Python 实现的一致性对照（离线，不启动 ROS/仿真）。

同一份输入折线（planner_bench acc_A/Dijkstra 的 raw_path 经 Python 视线捷径后的
nodes）分别交给：
  - 仓库 Python: diffbot_pathtrack.smoothers.BSplineSmoother（scipy splprep）
  - 叠加包 C++ : bspline_offline（Tikhonov 正则最小二乘）
输出两边的几何指标与曲线间最大点距，作为"移植没有跑偏"的定量证据。

用法: python3 tools/parity_check.py
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path("/home/hhf/bishe/diff-robot-navigation")
ROOT = Path("/home/hhf/bishe/2026-12-15/nav2_pathtrack")
sys.path.insert(0, str(REPO / "src" / "diffbot_pathtrack"))
sys.path.insert(0, str(REPO / "planner_bench"))

from planner_bench.grid_map import load_grid_map                     # noqa: E402
from diffbot_pathtrack.interfaces import Config, SmoothingInput      # noqa: E402
from diffbot_pathtrack.geometry import (ObstacleField, PolylineDistance,
                                        geometric_metrics)           # noqa: E402
from diffbot_pathtrack.smoothers import BSplineSmoother, shortcut_nodes  # noqa: E402


def main():
    results = ROOT / "results"
    results.mkdir(parents=True, exist_ok=True)
    with open(REPO / "src/diffbot_pathtrack/config/pathtrack.yaml",
              encoding="utf-8") as f:
        cfg = Config.from_dict(yaml.safe_load(f))
    with open(REPO / "planner_bench/results/benchmark.json",
              encoding="utf-8") as f:
        bench = json.load(f)

    rows = []
    for sid, planner in (("acc_A", "Dijkstra"), ("room_A", "A*"),
                         ("rest_A", "Dijkstra")):
        sc = next((s for s in bench["scenario_details"] if s["id"] == sid), None)
        if sc is None:
            continue
        rec = sc["planners"].get(planner, {})
        if not rec.get("success") or len(rec.get("raw_path", [])) < 2:
            continue
        raw = np.asarray(rec["raw_path"], dtype=float)
        map_path = REPO / sc["map"]
        grid = load_grid_map(str(map_path), inflate_radius=0.15)
        obstacle = ObstacleField.from_grid(grid)
        nodes = shortcut_nodes(raw, obstacle, cfg.smoothing.dense_step,
                               cfg.smoothing.min_node_spacing)

        data = SmoothingInput(
            scenario_id=sid, planner=planner, map_yaml=str(map_path),
            raw_points=raw, nodes=nodes,
            start=np.asarray(sc["start"], dtype=float),
            goal=np.asarray(sc["goal"], dtype=float))
        py_out = BSplineSmoother(cfg.smoothing, obstacle).smooth(data)
        py_xy = py_out.path.with_geometry(cfg.smoothing.dense_step).xy
        py_m = geometric_metrics(py_xy, cfg.smoothing.dense_step,
                                 cfg.smoothing.resample_step)
        py_dev = float(np.max(PolylineDistance(nodes)(py_xy)))

        tag = "%s_%s" % (sid, planner.replace("*", "star"))
        nodes_csv = results / ("parity_nodes_%s.csv" % tag)
        cpp_csv = results / ("parity_cpp_%s.csv" % tag)
        np.savetxt(nodes_csv, nodes, delimiter=",", fmt="%.6f")
        exe = ROOT / "ws/install/pathtrack_nav2/lib/pathtrack_nav2/bspline_offline"
        if not exe.exists():
            raise SystemExit("缺 %s，先跑 scripts/build.sh" % exe)
        proc = subprocess.run(
            [str(exe), str(nodes_csv), str(cpp_csv), "0.01"],
            capture_output=True, text=True, check=True)
        cpp_xy = np.loadtxt(cpp_csv, delimiter=",")
        cpp_m = geometric_metrics(cpp_xy, cfg.smoothing.dense_step,
                                  cfg.smoothing.resample_step)
        cpp_dev = float(np.max(PolylineDistance(nodes)(cpp_xy)))

        # 两条 1 cm 采样曲线的最大最近点距（对称）
        d_pc = np.min(np.linalg.norm(
            py_xy[:, None, :] - cpp_xy[None, :, :], axis=2), axis=1)
        d_cp = np.min(np.linalg.norm(
            cpp_xy[:, None, :] - py_xy[None, :, :], axis=2), axis=1)
        max_gap = float(max(d_pc.max(), d_cp.max()))

        rows.append({
            "input": tag, "nodes": int(len(nodes)),
            "py_max_curvature": round(py_m["max_curvature_1_m"], 4),
            "cpp_max_curvature": round(cpp_m["max_curvature_1_m"], 4),
            "py_deviation_max": round(py_dev, 4),
            "cpp_deviation_max": round(cpp_dev, 4),
            "py_c2_jump": round(py_m["c2_max_jump_1_m"], 4),
            "cpp_c2_jump": round(cpp_m["c2_max_jump_1_m"], 4),
            "py_length": round(py_m["length_m"], 3),
            "cpp_length": round(cpp_m["length_m"], 3),
            "curve_max_gap_m": round(max_gap, 4),
        })
        print(tag, json.dumps(rows[-1], ensure_ascii=False),
              "\n  cpp 候选:", proc.stdout.strip().splitlines()[:3], "...")

    out = {"rows": rows,
           "note": "Python 用 scipy splprep(s=delta^2*n)，C++ 用二阶差分 Tikhonov "
                   "正则 + lambda 网格；正则语义不同，故以几何指标与最大点距对照，"
                   "不要求逐点一致。"}
    with open(results / "parity.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
