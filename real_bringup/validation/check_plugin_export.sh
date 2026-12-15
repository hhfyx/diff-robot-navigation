#!/usr/bin/env bash
# 验证"硬件插件导出"补丁：不修改仓库，在临时工作空间重编译 diffbot_control，
# 再用实车 launch 启动 controller_manager，确认：
#   1. 打过补丁的 CMakeLists 能编译；
#   2. install 后 ament index 里出现 hardware_interface__pluginlib__plugin/diffbot_control；
#   3. ros2_control_node 日志出现 "Loading hardware 'DiffBotSerialSystem'"；
#   4. 不再出现 "class diffbot_control/DiffBotSerialSystem ... does not exist"。
#
# 预期（不是失败）：串口协议未实现，read()/write() 返回 ERROR，
#                   控制器最终无法 active，日志里会有相关错误。
#
# 用法： ./check_plugin_export.sh [输出目录]

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "$HERE/.." && pwd)"
REPO="${REPO:-/home/hhf/bishe/diff-robot-navigation}"
OUT="${1:-$HERE/results/plugin_export}"
PATCH="$BASE/ros2_control/patches/diffbot_control_plugin_export.patch"
REL_URDF="src/diff_chassis/urdf/diff_chassis.urdf.xacro"
URDF_PATCH="$BASE/ros2_control/patches/urdf_real_ros2_control.patch"
FAIL=0

mkdir -p "$OUT"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$REPO/install/setup.bash"
set -u
export ROS_DOMAIN_ID=47 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$OUT/roslog}"
mkdir -p "$ROS_LOG_DIR"

echo "[1] 补丁 dry-run"
if git -C "$REPO" apply --check "$PATCH"; then
  echo "  [ok]   插件导出补丁可应用"
else
  echo "  [FAIL] 插件导出补丁无法应用"; FAIL=1
  echo "OVERALL FAIL"; exit 1
fi

echo "[2] 临时工作空间编译（仓库不动）"
WS="$(mktemp -d /tmp/diffbot_plugin_ws.XXXXXX)"
URDF_TMP="$(mktemp -d /tmp/diffbot_plugin_urdf.XXXXXX)"
cleanup() {
  # 兜底清理可能残留的 controller_manager / robot_state_publisher
  for pid in $(pgrep -f "ros2_control_node.*diffbot_plugin_urdf" || true); do
    kill -9 "$pid" 2>/dev/null || true
  done
  rm -rf "$WS" "$URDF_TMP"
}
trap cleanup EXIT INT TERM

mkdir -p "$WS/src"
cp -r "$REPO/src/diffbot_control" "$WS/src/"
( cd "$WS" && patch -p1 --silent < "$PATCH" ) || { echo "  [FAIL] patch 应用失败"; exit 1; }
if colcon --log-base "$OUT/colcon_log" build --base-paths "$WS/src" \
     --build-base "$WS/build" --install-base "$WS/install" \
     --packages-select diffbot_control \
     --cmake-args -DCMAKE_BUILD_TYPE=Release \
     --event-handlers console_direct+ > "$OUT/build.log" 2>&1; then
  echo "  [ok]   编译通过"
else
  echo "  [FAIL] 编译失败，见 $OUT/build.log"
  tail -30 "$OUT/build.log" | sed 's/^/         /'
  FAIL=1
fi

echo "[3] ament 索引"
INDEX="$WS/install/diffbot_control/share/ament_index/resource_index/hardware_interface__pluginlib__plugin/diffbot_control"
if [ -f "$INDEX" ]; then
  echo "  [ok]   出现 $INDEX"
else
  echo "  [FAIL] 缺少 hardware_interface 插件索引"
  find "$WS/install/diffbot_control/share/ament_index" -type f 2>/dev/null | sed 's/^/         /'
  FAIL=1
fi

echo "[4] 实车 launch 冒烟（15 s，无硬件，预期控制器无法 active）"
mkdir -p "$URDF_TMP/src/diff_chassis/urdf"
cp "$REPO/$REL_URDF" "$URDF_TMP/$REL_URDF"
( cd "$URDF_TMP" && patch -p1 --silent < "$URDF_PATCH" ) || { echo "  [FAIL] URDF 补丁失败"; exit 1; }
xacro "$URDF_TMP/$REL_URDF" use_gazebo:=false > "$URDF_TMP/real.urdf" 2>"$OUT/xacro.err"

set +u
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

timeout --signal=INT --kill-after=5 15 \
  ros2 launch "$BASE/ros2_control/real_control.launch.py" \
  urdf:="$URDF_TMP/real.urdf" > "$OUT/launch.log" 2>&1
RC=$?
echo "  launch 退出码 $RC（124=按超时结束，属预期）"

if grep -q "Loading hardware 'DiffBotSerialSystem'" "$OUT/launch.log"; then
  echo "  [ok]   resource_manager 已尝试加载 DiffBotSerialSystem"
else
  echo "  [FAIL] 日志没有 'Loading hardware'，插件未被加载"
  FAIL=1
fi
if grep -q "does not exist" "$OUT/launch.log"; then
  echo "  [FAIL] 仍报插件不存在："
  grep -m3 "does not exist" "$OUT/launch.log" | sed 's/^/         /'
  FAIL=1
else
  echo "  [ok]   不再出现 'does not exist'"
fi
if grep -q "DiffBotSerialSystem 只是接口骨架" "$OUT/launch.log"; then
  echo "  [ok]   硬件接口 on_init 被执行（打印了骨架告警）"
else
  echo "  [info] 未见骨架告警，可能因插件的 read/write 先报错，属可接受"
fi

echo
if [ "$FAIL" -eq 0 ]; then echo "OVERALL PASS"; else echo "OVERALL FAIL"; fi
exit "$FAIL"
