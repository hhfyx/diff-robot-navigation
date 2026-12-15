#!/usr/bin/env bash
# 生成"硬件插件导出"补丁：让 controller_manager 能发现 DiffBotSerialSystem。
#
# 背景（实测）：
#   仓库 CMakeLists 只有
#     pluginlib_export_plugin_description_file(gazebo_ros2_control diffbot_control_plugins.xml)
#   导出到 gazebo_ros2_control__pluginlib__plugin；
#   而 controller_manager 按 hardware_interface::SystemInterface 查找，
#   只扫 hardware_interface__pluginlib__plugin，因此实车分支加载即崩溃：
#     "class diffbot_control/DiffBotSerialSystem ... does not exist"
#
# 补丁内容（纯新增/一行 install）：
#   * 新增 src/diffbot_control/diffbot_control_serial_plugins.xml（只声明串口类）
#   * CMakeLists 增加
#       pluginlib_export_plugin_description_file(hardware_interface diffbot_control_serial_plugins.xml)
#       install(FILES diffbot_control_serial_plugins.xml DESTINATION share/${PROJECT_NAME})
#
# 不修改仓库：在临时目录拼装、diff。
#
# 用法： ./make_plugin_patch.sh [--check]

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="${REPO:-/home/hhf/bishe/diff-robot-navigation}"
REL="src/diffbot_control"
PATCH="$HERE/patches/diffbot_control_plugin_export.patch"
XML="$HERE/patches/diffbot_control_serial_plugins.xml"

if [ "${1:-}" = "--check" ]; then
  git -C "$REPO" apply --check --verbose "$PATCH"
  echo "OK：插件导出补丁可干净应用"
  exit 0
fi

TMP="$(mktemp -d /tmp/diffbot_pluginpatch.XXXXXX)"
trap 'rm -rf "$TMP"' EXIT
mkdir -p "$TMP/a/$REL" "$TMP/b/$REL"
cp "$REPO/$REL/CMakeLists.txt" "$TMP/a/$REL/CMakeLists.txt"
cp "$REPO/$REL/CMakeLists.txt" "$TMP/b/$REL/CMakeLists.txt"
cp "$XML" "$TMP/b/$REL/diffbot_control_serial_plugins.xml"

python3 - "$TMP/b/$REL/CMakeLists.txt" <<'PY'
import sys

path = sys.argv[1]
with open(path, encoding='utf-8') as f:
    text = f.read()

anchor = ("pluginlib_export_plugin_description_file("
          "gazebo_ros2_control diffbot_control_plugins.xml)")
if anchor not in text:
    raise SystemExit('未找到 gazebo_ros2_control 的插件导出行')
if 'hardware_interface diffbot_control_serial_plugins.xml' in text:
    raise SystemExit('CMakeLists 已包含串口插件导出，拒绝重复插入')

text = text.replace(
    anchor,
    anchor + "\n"
    "# 实车：controller_manager 按 hardware_interface::SystemInterface 加载硬件插件，\n"
    "# 必须单独导出到 hardware_interface 的 pluginlib 索引，否则实车启动直接报\n"
    "# \"class diffbot_control/DiffBotSerialSystem ... does not exist\"。\n"
    "pluginlib_export_plugin_description_file("
    "hardware_interface diffbot_control_serial_plugins.xml)")

anchor_install = ("install(FILES diffbot_control_plugins.xml "
                  "DESTINATION share/${PROJECT_NAME})")
if anchor_install not in text:
    raise SystemExit('未找到 install(FILES ...) 行')
text = text.replace(
    anchor_install,
    anchor_install + "\n"
    "install(FILES diffbot_control_serial_plugins.xml "
    "DESTINATION share/${PROJECT_NAME})")

with open(path, 'w', encoding='utf-8') as f:
    f.write(text)
PY

( cd "$TMP" && diff -ruN a b > "$PATCH" ) || true
if [ ! -s "$PATCH" ]; then
  echo "[错误] 生成的补丁为空" >&2
  exit 2
fi
git -C "$REPO" apply --check --verbose "$PATCH"
echo "完成：$PATCH（仓库未被修改）"
