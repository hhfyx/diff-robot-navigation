#!/usr/bin/env bash
# sllidar_ros2 编译结果与可执行性检查（无雷达）。
#
# 检查项：
#   1. 独立工作空间里包可被 ros2 找到；
#   2. 源码提交 == 固定提交（可复现）；
#   3. sllidar_node 能用不存在的串口启动，并在超时前快速失败（不死循环、不崩栈）。
#
# 用法： ./check_sllidar.sh [输出目录]

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "$HERE/.." && pwd)"
WS="${SLLIDAR_WS:-$HOME/.cache/diffbot/sllidar_ws}"
PIN="34300099fadfc772965962dec837bf436706188f"
OUT="${1:-$HERE/results/sllidar}"
FAIL=0

mkdir -p "$OUT"

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "[FAIL] 没找到 $WS/install/setup.bash，请先运行 sllidar/build_sllidar.sh"
  exit 1
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u
export ROS_LOG_DIR="${ROS_LOG_DIR:-$OUT/roslog}"
mkdir -p "$ROS_LOG_DIR"
# 只走本机回环，避开 42/43/44 上的实验
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"
export ROS_LOCALHOST_ONLY=1

echo "[1] 包与可执行文件"
if ros2 pkg prefix sllidar_ros2 > "$OUT/pkg_prefix.txt" 2>&1; then
  echo "  [ok]   ros2 pkg prefix = $(cat "$OUT/pkg_prefix.txt")"
else
  echo "  [FAIL] ros2 找不到 sllidar_ros2"; FAIL=1
fi
ros2 pkg executables sllidar_ros2 | tee "$OUT/executables.txt"
grep -q sllidar_node "$OUT/executables.txt" && echo "  [ok]   sllidar_node 存在" || { echo "  [FAIL] 缺 sllidar_node"; FAIL=1; }

echo "[2] 源码提交"
ACTUAL="$(git -C "$WS/src/sllidar_ros2" rev-parse HEAD 2>/dev/null || echo unknown)"
if [ "$ACTUAL" = "$PIN" ]; then
  echo "  [ok]   HEAD=$ACTUAL（与固定提交一致）"
else
  echo "  [FAIL] HEAD=$ACTUAL，期望 $PIN"; FAIL=1
fi

echo "[3] 不存在的串口：应快速失败而不是挂住"
set +e
timeout 12 ros2 run sllidar_ros2 sllidar_node --ros-args \
  -p serial_port:=/dev/__no_such_lidar__ -p serial_baudrate:=115200 \
  > "$OUT/node_no_device.log" 2>&1
RC=$?
set -e
if [ "$RC" -eq 124 ]; then
  echo "  [FAIL] 12 s 未退出（可能死循环重试）"
  FAIL=1
elif [ "$RC" -ne 0 ]; then
  echo "  [ok]   非零退出码 $RC（预期失败）"
else
  echo "  [FAIL] 无设备却退出码 0"
  FAIL=1
fi
tail -6 "$OUT/node_no_device.log" | sed 's/^/         /'

echo
if [ "$FAIL" -eq 0 ]; then echo "OVERALL PASS"; else echo "OVERALL FAIL"; fi
exit "$FAIL"
