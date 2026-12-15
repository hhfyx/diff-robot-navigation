#!/usr/bin/env bash
# 无硬件验证：所有 launch 能否被解析，以及默认值是否为实车取值。
#
# 只做 `ros2 launch <file> --show-args`，不真正启动节点（不碰硬件、不起 Gazebo）。
# 需要先 source 仓库 install（diffbot_bringup / diffbot_nav / diff_chassis_description）。
#
# 用法： ./check_launch_args.sh [输出目录]

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "$HERE/.." && pwd)"
REPO="${REPO:-/home/hhf/bishe/diff-robot-navigation}"
OUT="${1:-$HERE/results/launch}"
FAIL=0

mkdir -p "$OUT"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$REPO/install/setup.bash"
SLLIDAR_WS="${SLLIDAR_WS:-$HOME/.cache/diffbot/sllidar_ws}"
if [ -f "$SLLIDAR_WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$SLLIDAR_WS/install/setup.bash"
fi
set -u
export ROS_LOG_DIR="${ROS_LOG_DIR:-$OUT/roslog}"
mkdir -p "$ROS_LOG_DIR"

expect() { # expect <文件> <固定字符串> <说明>
  if grep -qF -- "$2" "$1"; then
    echo "  [ok]   $3"
  else
    echo "  [FAIL] $3（缺少：$2）"
    FAIL=1
  fi
}

show_args() { # show_args <launch> <日志名>
  local launch="$1" name="$2"
  if ros2 launch "$launch" --show-args > "$OUT/$name.show_args.txt" 2>&1; then
    echo "  [ok]   $name 解析成功"
  else
    echo "  [FAIL] $name 解析失败："
    tail -12 "$OUT/$name.show_args.txt" | sed 's/^/         /'
    FAIL=1
    return 1
  fi
}

echo "[1] 01 sllidar_a2.launch.py"
if show_args "$BASE/sllidar/sllidar_a2.launch.py" sllidar; then
  expect "$OUT/sllidar.show_args.txt" "(default: '/dev/rplidar')" "默认串口 /dev/rplidar"
  expect "$OUT/sllidar.show_args.txt" "(default: 'lidar_link')" "默认 frame_id lidar_link"
  expect "$OUT/sllidar.show_args.txt" "(default: 'Sensitivity')" "默认 scan_mode Sensitivity"
  expect "$OUT/sllidar.show_args.txt" "(default: 'false')" "use_sim_time 默认 false"
fi

echo "[2] 02 imu.launch.py"
if show_args "$BASE/imu/imu.launch.py" imu; then
  expect "$OUT/imu.show_args.txt" "(default: '/dev/imu')" "默认串口 /dev/imu"
  expect "$OUT/imu.show_args.txt" "(default: 'imu_link')" "默认 frame_id imu_link"
  expect "$OUT/imu.show_args.txt" "(default: 'wit')" "默认协议 wit（待核对）"
  expect "$OUT/imu.show_args.txt" "(default: 'false')" "use_sim_time 默认 false"
fi

echo "[3] 03 real_control.launch.py"
if show_args "$BASE/ros2_control/real_control.launch.py" real_control; then
  expect "$OUT/real_control.show_args.txt" "(default: 'false')" "use_sim_time 默认 false"
  expect "$OUT/real_control.show_args.txt" "real_ros2_control.yaml" "默认控制器参数为实车副本"
fi

echo "[4] 04 实车参数副本 launch"
for name in bringup mapping localization nav; do
  launch="$BASE/params/launch/$name.launch.py"
  if show_args "$launch" "04_$name"; then
    expect "$OUT/04_$name.show_args.txt" "(default: 'false')" "use_sim_time 默认 false"
  fi
done
expect "$OUT/04_bringup.show_args.txt" "params/config/ekf.yaml" "bringup 默认 EKF 参数指向副本"
expect "$OUT/04_mapping.show_args.txt" "params/config/slam_toolbox.yaml" "mapping 默认 SLAM 参数指向副本"
expect "$OUT/04_nav.show_args.txt" "params/config/nav2_params.yaml" "nav 默认 Nav2 参数指向副本"

echo
if [ "$FAIL" -eq 0 ]; then echo "OVERALL PASS"; else echo "OVERALL FAIL"; fi
exit "$FAIL"
