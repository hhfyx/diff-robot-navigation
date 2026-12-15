#!/usr/bin/env python3
"""参数副本校验：类型 + 与仓库原文件的结构化差异（只允许约定内的改动）。

判据：
  1. ekf.yaml：frequency 是 float 50.0；新增 use_sim_time=false；其余键值与原文件一致；
  2. slam_toolbox.yaml：transform_publish_period 是 float 0.02；新增 use_sim_time=false；其余一致；
  3. nav2_params.yaml：13 处 use_sim_time 全为 False，且差异只出现在 use_sim_time；
  4. params/launch 下四个 launch：语法可编译，且不再出现 use_sim_time 默认 true。

用法：
    python3 validate_configs.py --json-out results/configs.json
"""

import argparse
import json
import os
import py_compile
import sys
import tempfile

import yaml

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.environ.get("REPO", "/home/hhf/bishe/diff-robot-navigation")
COPIES = os.path.join(BASE, "params")

PAIRS = [
    ("ekf.yaml",
     os.path.join(REPO, "src/diffbot_bringup/config/ekf.yaml"),
     os.path.join(COPIES, "config/ekf.yaml"),
     {"frequency", "use_sim_time"}),
    ("slam_toolbox.yaml",
     os.path.join(REPO, "src/diffbot_bringup/config/slam_toolbox.yaml"),
     os.path.join(COPIES, "config/slam_toolbox.yaml"),
     {"transform_publish_period", "use_sim_time"}),
    ("nav2_params.yaml",
     os.path.join(REPO, "src/diffbot_nav/config/nav2_params.yaml"),
     os.path.join(COPIES, "config/nav2_params.yaml"),
     {"use_sim_time"}),
]


def diff_paths(a, b, prefix=""):
    """返回 (changed, added, removed) 的键路径集合。"""
    changed, added, removed = set(), set(), set()
    if isinstance(a, dict) and isinstance(b, dict):
        for key in a.keys() - b.keys():
            removed.add(prefix + str(key))
        for key in b.keys() - a.keys():
            added.add(prefix + str(key))
        for key in a.keys() & b.keys():
            c, ad, rm = diff_paths(a[key], b[key], prefix + str(key) + ".")
            changed |= c
            added |= ad
            removed |= rm
    elif isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        for i, (x, y) in enumerate(zip(a, b)):
            c, ad, rm = diff_paths(x, y, prefix + str(i) + ".")
            changed |= c
            added |= ad
            removed |= rm
    elif a != b:
        changed.add(prefix.rstrip("."))
    return changed, added, removed


def leaf_keys(paths):
    return {p.split(".")[-1] for p in paths}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json-out", default="")
    args = parser.parse_args()

    failures = []
    report = {"pairs": [], "launch": []}

    for name, orig_path, copy_path, allowed in PAIRS:
        entry = {"file": name, "original": orig_path, "copy": copy_path}
        try:
            with open(orig_path, encoding="utf-8") as f:
                orig = yaml.safe_load(f)
            with open(copy_path, encoding="utf-8") as f:
                copy = yaml.safe_load(f)
        except Exception as exc:  # noqa: BLE001
            failures.append("%s 读取失败：%s" % (name, exc))
            entry["pass"] = False
            report["pairs"].append(entry)
            continue

        changed, added, removed = diff_paths(orig, copy)
        unexpected = (leaf_keys(changed) - allowed
                      | leaf_keys(added) - allowed
                      | removed)
        entry.update({
            "changed": sorted(changed),
            "added": sorted(added),
            "removed": sorted(removed),
            "unexpected": sorted(unexpected),
        })

        checks = []
        if name == "ekf.yaml":
            freq = copy["ekf_filter_node"]["ros__parameters"].get("frequency")
            sim = copy["ekf_filter_node"]["ros__parameters"].get("use_sim_time")
            checks.append(("frequency 为 float 50.0", isinstance(freq, float) and freq == 50.0, freq))
            checks.append(("use_sim_time 为 bool False", sim is False, sim))
            cfg = copy["ekf_filter_node"]["ros__parameters"]["odom0_config"]
            checks.append(("odom0_config 15 位 bool", len(cfg) == 15 and all(isinstance(x, bool) for x in cfg), len(cfg)))
        elif name == "slam_toolbox.yaml":
            period = copy["slam_toolbox"]["ros__parameters"].get("transform_publish_period")
            sim = copy["slam_toolbox"]["ros__parameters"].get("use_sim_time")
            checks.append(("transform_publish_period 为 float 0.02",
                           isinstance(period, float) and abs(period - 0.02) < 1e-9, period))
            checks.append(("use_sim_time 为 bool False", sim is False, sim))
            checks.append(("resolution 仍为 0.05",
                           copy["slam_toolbox"]["ros__parameters"]["resolution"] == 0.05,
                           copy["slam_toolbox"]["ros__parameters"]["resolution"]))
        else:
            values = []

            def walk(node):
                if isinstance(node, dict):
                    for k, v in node.items():
                        if k == "use_sim_time":
                            values.append(v)
                        walk(v)
                elif isinstance(node, list):
                    for item in node:
                        walk(item)

            walk(copy)
            checks.append(("use_sim_time 共 13 处且全 False",
                           len(values) == 13 and all(v is False for v in values),
                           [len(values), all(v is False for v in values)]))
            checks.append(("差异只出现在 use_sim_time",
                           not unexpected, sorted(unexpected)))
            checks.append(("amcl 段仍保留 base_frame_id",
                           copy["amcl"]["ros__parameters"]["base_frame_id"] == "base_footprint",
                           copy["amcl"]["ros__parameters"]["base_frame_id"]))

        if name != "nav2_params.yaml":
            checks.append(("无约定外差异", not unexpected, sorted(unexpected)))

        entry["checks"] = [{"name": n, "pass": bool(p), "value": v} for n, p, v in checks]
        entry["pass"] = all(p for _, p, _ in checks)
        if not entry["pass"]:
            failures.append("%s 校验未通过" % name)
        report["pairs"].append(entry)
        print("[%s] %s" % (name, "PASS" if entry["pass"] else "FAIL"))
        for label, ok, value in checks:
            print("    %-38s %s (实测 %s)" % (label, "ok" if ok else "FAIL", value))

    # launch 副本：语法 + 默认值
    launch_dir = os.path.join(COPIES, "launch")
    for fname in ("bringup.launch.py", "mapping.launch.py",
                  "localization.launch.py", "nav.launch.py"):
        path = os.path.join(launch_dir, fname)
        entry = {"file": fname, "path": path}
        try:
            with tempfile.TemporaryDirectory() as tmp:
                py_compile.compile(path, cfile=os.path.join(tmp, "x.pyc"), doraise=True)
            with open(path, encoding="utf-8") as f:
                text = f.read()
            bad = '"use_sim_time", default_value="true"' in text
            entry["pass"] = not bad
            entry["checks"] = [{"name": "语法可编译", "pass": True, "value": True},
                               {"name": "use_sim_time 默认不再为 true", "pass": not bad, "value": not bad}]
        except Exception as exc:  # noqa: BLE001
            entry["pass"] = False
            entry["checks"] = [{"name": "语法可编译", "pass": False, "value": str(exc)}]
        if not entry["pass"]:
            failures.append("%s 校验未通过" % fname)
        report["launch"].append(entry)
        print("[%s] %s" % (fname, "PASS" if entry["pass"] else "FAIL"))
        for item in entry["checks"]:
            print("    %-38s %s" % (item["name"], "ok" if item["pass"] else "FAIL"))

    report["pass"] = not failures
    report["failures"] = failures
    if args.json_out:
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
    print("OVERALL %s" % ("PASS" if report["pass"] else "FAIL"))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
