#!/usr/bin/env bash
# 一键跑完所有无硬件验证，结果写到 validation/results/<时间戳>/。
#
# 不启动 Gazebo、不接硬件、不装系统包、不改仓库。
# ROS 域固定 47（避开 42/43/44/45），只走本机回环。
#
# 用法： ./run_all.sh

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "$HERE/.." && pwd)"
REPO="${REPO:-/home/hhf/bishe/diff-robot-navigation}"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="$HERE/results/$STAMP"
mkdir -p "$OUT"

# check_imu 直接 import rclpy，必须在当前 shell 先 source ROS
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$REPO/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$REPO/install/setup.bash"
fi
set -u

export ROS_DOMAIN_ID=47
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_LOG_DIR="$OUT/roslog"
export PYTHONUNBUFFERED=1
mkdir -p "$ROS_LOG_DIR"

declare -a NAMES=() CODES=()

run_step() { # run_step <名称> <命令...>
  local name="$1"; shift
  echo "==================== $name ===================="
  local log="$OUT/${name}.log"
  "$@" 2>&1 | tee "$log"
  local code=${PIPESTATUS[0]}
  NAMES+=("$name")
  CODES+=("$code")
  echo
  return 0
}

chmod +x "$HERE"/*.sh "$BASE/ros2_control"/*.sh 2>/dev/null || true

run_step patch        "$HERE/check_patch.sh" "$OUT/patch"
run_step configs      python3 "$HERE/validate_configs.py" --json-out "$OUT/configs.json"
run_step udev         python3 "$HERE/check_udev.py" --json-out "$OUT/udev.json"
run_step sllidar      "$HERE/check_sllidar.sh" "$OUT/sllidar"
run_step plugin_export "$HERE/check_plugin_export.sh" "$OUT/plugin_export"
run_step launch_args  "$HERE/check_launch_args.sh" "$OUT/launch"
run_step imu          python3 "$HERE/check_imu.py" --json-out "$OUT/imu.json"

echo "==================== 汇总 ===================="
FAIL=0
for i in "${!NAMES[@]}"; do
  [ "${CODES[$i]}" -ne 0 ] && FAIL=1
done
{
  echo "real_bringup 无硬件验证 $STAMP"
  echo "ROS_DOMAIN_ID=47 ROS_LOCALHOST_ONLY=1 RMW=$RMW_IMPLEMENTATION"
  echo
  for i in "${!NAMES[@]}"; do
    status="PASS"
    [ "${CODES[$i]}" -ne 0 ] && status="FAIL"
    printf '%-12s %-4s exit=%s\n' "${NAMES[$i]}" "$status" "${CODES[$i]}"
  done
  echo
  echo "产物：$OUT"
  echo "仓库状态："
  git -C "$REPO" status --porcelain || true
} > "$OUT/summary.txt"
cat "$OUT/summary.txt"

echo
if [ "$FAIL" -eq 0 ]; then echo "OVERALL PASS（$OUT）"; else echo "OVERALL FAIL（$OUT）"; fi
exit "$FAIL"
