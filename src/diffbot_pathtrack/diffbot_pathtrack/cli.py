"""任务 7 一键复现入口：读 planner_bench 已入库路径 → 平滑 → 纯跟踪 → 指标与图。

只读仓库内 `planner_bench/results/benchmark.json` 与地图，不改动规划器源码与结果；
产物写入本包 `results/`（与 planner_bench/results 的组织方式一致）。

用法：
    python3 src/diffbot_pathtrack/run_smoothing_tracking.py
    python3 -m diffbot_pathtrack.cli --scenarios acc_A rest_A
    ros2 run diffbot_pathtrack smoothing_tracking_bench
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import sys
from pathlib import Path as FsPath

import numpy as np
import yaml

# .../<repo>/src/diffbot_pathtrack/diffbot_pathtrack/cli.py
PKG_DIR = FsPath(__file__).resolve().parent
PKG_ROOT = PKG_DIR.parent
REPO = PKG_ROOT.parents[1]

# 复用仓库已有的离线栅格与规划结果（只读）
sys.path.insert(0, str(REPO / "planner_bench"))

from planner_bench.grid_map import load_grid_map          # noqa: E402

from . import evaluate as ev                              # noqa: E402
from . import plotting                                    # noqa: E402
from .geometry import (ObstacleField, Path, PolylineDistance,
                       polyline_length)                   # noqa: E402
from .interfaces import Config, SmoothingInput, TrackingInput  # noqa: E402
from .pure_pursuit import PurePursuitTracker              # noqa: E402
from .smoothers import evaluate_path, make_smoothers, shortcut_nodes  # noqa: E402

STAGES = ("raw", "nodes", "bezier", "bspline")


def _sha256(path: FsPath) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _initial_pose(ref: Path, offset: float) -> np.ndarray:
    p0 = ref.xy[0]
    h0 = float(ref.heading[0])
    return np.array([p0[0] - offset * np.sin(h0),
                     p0[1] + offset * np.cos(h0), h0], dtype=float)


def _rel(path: FsPath, base: FsPath) -> str:
    try:
        return str(path.resolve().relative_to(base.resolve()))
    except ValueError:
        return str(path)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="任务 7：路径平滑 + 纯跟踪评估")
    ap.add_argument("--config", default=str(PKG_ROOT / "config" / "pathtrack.yaml"))
    ap.add_argument("--bench", default=str(
        REPO / "planner_bench" / "results" / "benchmark.json"))
    ap.add_argument("--out", default=str(PKG_ROOT / "results"))
    ap.add_argument("--figdir", default=str(PKG_ROOT / "results" / "figures"))
    ap.add_argument("--scenarios", nargs="*", default=None)
    ap.add_argument("--no-figures", action="store_true")
    args = ap.parse_args(argv)

    with open(args.config, "r", encoding="utf-8") as f:
        raw_cfg = yaml.safe_load(f)
    cfg = Config.from_dict(raw_cfg)

    bench_path = FsPath(args.bench)
    with open(bench_path, "r", encoding="utf-8") as f:
        bench = json.load(f)

    out_dir = FsPath(args.out)
    fig_dir = FsPath(args.figdir)
    out_dir.mkdir(parents=True, exist_ok=True)
    fig_dir.mkdir(parents=True, exist_ok=True)

    tracker = PurePursuitTracker(cfg.tracker, cfg.vehicle,
                                 cfg.smoothing.max_curvature)
    dense = cfg.smoothing.dense_step

    grid_cache = {}
    smooth_rows, track_rows = [], []
    plot_scenarios = []
    examples = []

    scenarios = bench["scenario_details"]
    if args.scenarios:
        wanted = set(args.scenarios)
        scenarios = [s for s in scenarios if s["id"] in wanted]

    for sc in scenarios:
        map_path = REPO / sc["map"]
        if str(map_path) not in grid_cache:
            grid_cache[str(map_path)] = load_grid_map(str(map_path),
                                                      inflate_radius=0.15)
        grid = grid_cache[str(map_path)]
        obstacle = ObstacleField.from_grid(grid)
        smoothers = make_smoothers(cfg.smoothing, obstacle)
        start = np.asarray(sc["start"], dtype=float)
        goal = np.asarray(sc["goal"], dtype=float)

        scenario_plot = {"id": sc["id"], "map": sc["map_name"], "grid": grid,
                         "start": start, "goal": goal, "paths": {}}
        print("[%s] %s" % (sc["map_name"], sc["id"]))

        for planner, rec in sc["planners"].items():
            if not rec.get("success") or len(rec.get("raw_path", [])) < 2:
                print("  %-8s skip (no path)" % planner)
                continue
            raw = np.asarray(rec["raw_path"], dtype=float)
            nodes = shortcut_nodes(raw, obstacle, dense,
                                   cfg.smoothing.min_node_spacing)
            raw_dist = PolylineDistance(raw, dense_step=0.005)
            nodes_dist = PolylineDistance(nodes, dense_step=0.005)
            raw_len = polyline_length(raw)

            stage_xy = {"raw": raw, "nodes": nodes}
            for stage in ("raw", "nodes"):
                ref = raw_dist if stage == "raw" else nodes_dist
                cand = evaluate_path(stage_xy[stage], start, goal, ref,
                                     obstacle, cfg.smoothing, raw_dist)
                smooth_rows.append(ev.smoothing_row(
                    sc["id"], planner, sc["map_name"], stage, cand.metrics,
                    raw_len, cand.feasible, {}, "; ".join(cand.reasons)))

            data = SmoothingInput(scenario_id=sc["id"], planner=planner,
                                  map_yaml=sc["map"], raw_points=raw,
                                  nodes=nodes, start=start, goal=goal)
            for smoother in smoothers:
                out = smoother.smooth(data)
                cand = evaluate_path(out.path.xy, start, goal, nodes_dist,
                                     obstacle, cfg.smoothing, raw_dist)
                stage_xy[out.method] = out.path.xy
                smooth_rows.append(ev.smoothing_row(
                    sc["id"], planner, sc["map_name"], out.method,
                    cand.metrics, raw_len, out.feasible, out.params,
                    out.message))

            scenario_plot["paths"][planner] = stage_xy

            # ---------------- 纯跟踪
            for stage in STAGES:
                if stage not in stage_xy:
                    continue
                path = Path(stage_xy[stage]).with_geometry(dense)
                for offset in cfg.tracker.lateral_offsets:
                    res = tracker.track(TrackingInput(
                        reference=path, initial_pose=_initial_pose(path, offset),
                        label=stage, offset=offset))
                    track_rows.append(ev.tracking_row(
                        sc["id"], planner, sc["map_name"], stage, offset,
                        res.stats))
                    if stage == "bspline" and abs(offset) < 1e-9:
                        examples.append((sc["id"], planner, stage, res))
            print("  %-8s raw=%d pts, nodes=%d pts, %s" %
                  (planner, len(raw), len(nodes),
                   " ".join("%s:%s" % (s, "OK" if
                                       all(r["feasible"] for r in smooth_rows
                                           if r["scenario"] == sc["id"] and
                                           r["planner"] == planner and
                                           r["stage"] == s) else "NG")
                            for s in ("bezier", "bspline"))))

        plot_scenarios.append(scenario_plot)

    if not smooth_rows:
        raise SystemExit("没有可用路径，检查 benchmark.json 与 --scenarios 过滤")

    ev.write_csv(str(out_dir / "smoothing_metrics.csv"), smooth_rows,
                 ev.SMOOTH_FIELDS)
    ev.write_csv(str(out_dir / "tracking_metrics.csv"), track_rows,
                 ev.TRACK_FIELDS)

    smooth_agg = ev.aggregate_smoothing(smooth_rows)
    track_agg = ev.aggregate_tracking(track_rows)

    meta = {"bench_sha256": _sha256(bench_path),
            "bench_generated_at": bench.get("generated_at", "")}
    summary = {
        "input": {"benchmark": _rel(bench_path, REPO),
                  "sha256": meta["bench_sha256"],
                  "generated_at": meta["bench_generated_at"]},
        "environment": {"python": platform.python_version(),
                        "numpy": np.__version__,
                        "platform": platform.platform()},
        "config": raw_cfg,
        "smoothing_aggregate": smooth_agg,
        "tracking_aggregate": track_agg,
        "n_paths": len({(r["scenario"], r["planner"]) for r in smooth_rows}),
        "n_tracking_runs": len(track_rows),
    }
    with open(out_dir / "summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    report = ev.build_report(smooth_agg, track_agg, smooth_rows, track_rows,
                             raw_cfg, meta)
    with open(out_dir / "report.md", "w", encoding="utf-8") as f:
        f.write(report)

    # ---------------- 图
    if not args.no_figures:
        for sc_plot in plot_scenarios:
            plotting.plot_scenario_paths(
                sc_plot["grid"], sc_plot,
                str(fig_dir / ("paths_%s.png" % sc_plot["id"])))
        plotting.plot_smoothing_metrics(smooth_agg,
                                        str(fig_dir / "smoothing_metrics.png"))
        if plot_scenarios:
            plotting.plot_curvature_profiles(
                plot_scenarios[0], str(fig_dir / "curvature_profiles.png"))
        plotting.plot_tracking_metrics(track_agg,
                                       str(fig_dir / "tracking_metrics.png"))
        for sid, planner, stage, res in examples[:3]:
            sc_plot = next(p for p in plot_scenarios if p["id"] == sid)
            payload = {"x": res.x, "y": res.y, "t": res.t, "v": res.v,
                       "e_y": res.e_y, "offset": res.offset}
            plotting.plot_tracking_example(
                sc_plot["grid"], sc_plot, planner, stage, payload,
                str(fig_dir / ("tracking_example_%s_%s.png"
                               % (sid, planner.replace("*", "")))))

    print("\n输出：%s" % out_dir)
    print("  smoothing_metrics.csv / tracking_metrics.csv / summary.json"
          " / report.md / figures/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
