#!/usr/bin/env bash
# 在独立工作空间编译 sllidar_ros2（RPLIDAR A2 驱动），可重复执行。
#
# 为什么独立工作空间：
#   1. 第三方源码与编译产物放在 ws_sllidar/（已 .gitignore），不混入版本库；
#   2. 第三方源码可随时删掉重建，和自研包解耦；
#   3. 升级雷达驱动时只需覆盖 ws_sllidar，不影响其他包。
#
# 源码来源（唯一联网点，已确认可访问）：
#   https://github.com/Slamtec/sllidar_ros2
#   默认分支 main，仓库没有 release tag；这里固定到实测过的提交：
#   34300099fadfc772965962dec837bf436706188f（2024-06-17，"bugfix:set the minimum distance to 5cm"）
#   固定提交而不是跟 main，是为了让 A2 的扫描行为可复现。
#
# 用法：
#   ./build_sllidar.sh                 # 克隆/更新 + 编译 + 自检
#   WS=/tmp/sllidar_ws ./build_sllidar.sh
#   SKIP_CLONE=1 ./build_sllidar.sh    # 源码已就位时只编译
#   ./build_sllidar.sh --clean         # 先删工作空间再全量重建
#
# 不做的事：
#   * 不 apt 安装任何系统包（依赖只有 rclcpp / sensor_msgs / std_srvs，Humble 自带）；
#   * 不写 udev 规则（见 imu/udev/99-rplidar.rules，需要实测 USB 序列号）。

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-${SLLIDAR_WS:-$HOME/.cache/diffbot/sllidar_ws}}"
SRC="$WS/src/sllidar_ros2"
REPO_URL="${REPO_URL:-https://github.com/Slamtec/sllidar_ros2}"
PIN_COMMIT="${PIN_COMMIT:-34300099fadfc772965962dec837bf436706188f}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

if [ "${1:-}" = "--clean" ]; then
  echo "[0/5] --clean：删除 $WS"
  rm -rf "$WS"
fi

echo "[1/5] 检查 ROS 环境"
if [ ! -f "$ROS_SETUP" ]; then
  echo "[错误] 找不到 $ROS_SETUP" >&2
  exit 2
fi
# set -u 下 source ROS 的 setup.bash 会因未定义变量报错，source 期间临时关闭
set +u
# shellcheck disable=SC1091
source "$ROS_SETUP"
set -u
if ! command -v colcon >/dev/null 2>&1; then
  echo "[错误] 找不到 colcon，请先安装 python3-colcon-common-extensions" >&2
  exit 2
fi
echo "      ROS_DISTRO=$ROS_DISTRO  colcon=$(command -v colcon)"

echo "[2/5] 准备源码（$REPO_URL）"
mkdir -p "$WS/src"
if [ "${SKIP_CLONE:-0}" != "1" ] && [ ! -d "$SRC/.git" ]; then
  # 只克隆需要的提交：--no-checkout 后单独 fetch，避免把整个历史拖下来
  git init -q "$SRC"
  git -C "$SRC" remote add origin "$REPO_URL"
  git -C "$SRC" fetch -q --depth 1 origin "$PIN_COMMIT"
  git -C "$SRC" checkout -q FETCH_HEAD
fi
if [ ! -f "$SRC/package.xml" ]; then
  echo "[错误] $SRC 不是一个 sllidar_ros2 源码目录" >&2
  exit 2
fi
ACTUAL="$(git -C "$SRC" rev-parse HEAD 2>/dev/null || echo unknown)"
echo "      源码 HEAD=$ACTUAL"
if [ "$ACTUAL" != "$PIN_COMMIT" ]; then
  echo "[警告] 当前提交与固定提交不一致（期望 $PIN_COMMIT）"
  echo "       如需复现实验请检查是否手动改过源码"
fi

echo "[3/5] colcon build（Release）"
# 本机 ~/.ros 不可写（沙箱/权限），把 ros2 launch 的日志目录放到工作空间内
export ROS_LOG_DIR="${ROS_LOG_DIR:-$HERE/ros_log}"
mkdir -p "$ROS_LOG_DIR"
cd "$WS"
colcon build --symlink-install \
  --packages-select sllidar_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --event-handlers console_direct+

echo "[4/5] 自检：包、可执行文件、launch 参数"
set +u
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u
ros2 pkg prefix sllidar_ros2
ros2 pkg executables sllidar_ros2

echo "[5/5] A2 专用 launch 参数（不启动节点）"
ros2 launch "$HERE/sllidar_a2.launch.py" --show-args

cat <<EOF

完成。使用方式（每次新终端）：
  source $ROS_SETUP
  source $WS/install/setup.bash
  ros2 launch $HERE/sllidar_a2.launch.py serial_port:=/dev/rplidar

上实车前必做：
  1. 用 udevadm 查 USB 序列号，填 imu/udev/99-rplidar.rules；
  2. 确认 /dev/rplidar 权限（dialout 组）；
  3. ros2 topic hz /scan 应为 ~10 Hz，ros2 topic echo /scan --once 检查 frame_id=lidar_link。
EOF
