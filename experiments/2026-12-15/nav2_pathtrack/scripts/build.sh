#!/bin/bash
# 独立 build/install 目录编译 pathtrack_nav2 叠加包（不触碰仓库工作空间）。
set -o pipefail

ROOT=/home/hhf/bishe/2026-12-15/nav2_pathtrack
WS=$ROOT/ws
LOG=$ROOT/logs/build.log
mkdir -p "$ROOT/logs"

export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash

cd "$WS" || exit 1
echo "BUILD $(date '+%F %T')" | tee "$LOG"
colcon build --symlink-install \
  --packages-select pathtrack_nav2 \
  --build-base "$WS/build" --install-base "$WS/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  2>&1 | tee -a "$LOG"
RC=${PIPESTATUS[0]}
echo "BUILD_RC=$RC" | tee -a "$LOG"
exit "$RC"
