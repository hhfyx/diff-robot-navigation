#!/usr/bin/env python3
"""udev 规则草稿静态检查（本机 systemd 249 没有 `udevadm verify`，只能查语法结构）。

检查项：
  * 非注释行能被 udev 的 KEY=="value", KEY+="value" 语法解析；
  * 每条规则都有 SUBSYSTEM/KERNEL/SYMLINK，且 SYMLINK 名字符合约定；
  * 三条规则里的 SYMLINK 不重复；
  * 统计仍待实测的占位符（<待实测>）——这是**预期状态**，不算失败。

用法：
    python3 check_udev.py --json-out results/udev.json
"""

import argparse
import json
import os
import re
import sys

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UDEV_DIR = os.path.join(BASE, "imu", "udev")

EXPECTED = {
    "99-diffbot.rules": "diffbot",
    "99-rplidar.rules": "rplidar",
    "99-imu.rules": "imu",
}

KEY_RE = re.compile(r'^([A-Z]+(?:\{[^}]+\})?)(\+?=+)(".*"|.*)$')
PLACEHOLDER = "<待实测>"


def parse_rule(line):
    fields = []
    depth = 0
    current = ""
    for ch in line:
        if ch == '"':
            depth ^= 1
        if ch == "," and depth == 0:
            fields.append(current.strip())
            current = ""
            continue
        current += ch
    fields.append(current.strip())
    result = []
    for field in fields:
        if not field:
            return None, "空字段（多余逗号？）"
        match = KEY_RE.match(field)
        if not match:
            return None, "无法解析字段：%r" % field
        key, op, value = match.groups()
        if not (value.startswith('"') and value.endswith('"')):
            return None, "值必须用双引号：%r" % field
        result.append((key, op, value.strip('"')))
    return result, None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json-out", default="")
    args = parser.parse_args()

    report = {"files": [], "pass": True}
    symlinks = {}
    placeholders = 0

    for name, expected_link in EXPECTED.items():
        path = os.path.join(UDEV_DIR, name)
        entry = {"file": name, "path": path, "rules": [], "errors": []}
        try:
            with open(path, encoding="utf-8") as f:
                lines = f.readlines()
        except OSError as exc:
            entry["errors"].append("读取失败：%s" % exc)
            report["pass"] = False
            report["files"].append(entry)
            continue

        for lineno, raw in enumerate(lines, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            fields, error = parse_rule(line)
            if error:
                entry["errors"].append("第 %d 行：%s" % (lineno, error))
                continue
            keys = {key for key, _, _ in fields}
            values = {key: value for key, _, value in fields}
            missing = {"SUBSYSTEM", "KERNEL", "SYMLINK"} - keys
            if missing:
                entry["errors"].append("第 %d 行缺字段 %s" % (lineno, sorted(missing)))
            if values.get("SYMLINK") != expected_link:
                entry["errors"].append(
                    "第 %d 行 SYMLINK=%r，期望 %r" % (lineno, values.get("SYMLINK"), expected_link))
            if values.get("SUBSYSTEM") != "tty":
                entry["errors"].append("第 %d 行 SUBSYSTEM 不是 tty" % lineno)
            if "serial" not in " ".join(keys):
                entry["errors"].append("第 %d 行没有按 ATTRS{serial} 匹配" % lineno)
            for key, _, value in fields:
                if value == PLACEHOLDER:
                    placeholders += 1
            symlinks[name] = values.get("SYMLINK")
            entry["rules"].append({
                "line": lineno,
                "fields": ["%s%s\"%s\"" % (k, op, v) for k, op, v in fields],
                "placeholders": [k for k, _, v in fields if v == PLACEHOLDER],
            })

        if not entry["rules"]:
            entry["errors"].append("没有任何规则行")
        entry["pass"] = not entry["errors"]
        if not entry["pass"]:
            report["pass"] = False
        print("[%s] %s" % (name, "PASS" if entry["pass"] else "FAIL"))
        for error in entry["errors"]:
            print("    [FAIL] %s" % error)
        for rule in entry["rules"]:
            print("    规则 %d：待填字段 %s" % (rule["line"], rule["placeholders"] or "无"))
        report["files"].append(entry)

    duplicates = [k for k, v in symlinks.items() if list(symlinks.values()).count(v) > 1]
    if duplicates:
        report["pass"] = False
        print("    [FAIL] SYMLINK 重复：%s" % duplicates)

    report["placeholder_count"] = placeholders
    report["note"] = ("占位符 %d 个是预期状态：idVendor/idProduct/serial 必须用 udevadm 实测后填写；"
                      "本机 systemd 249 无 udevadm verify 子命令，未做内核级校验。" % placeholders)
    if args.json_out:
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
    print(report["note"])
    print("OVERALL %s" % ("PASS" if report["pass"] else "FAIL"))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
