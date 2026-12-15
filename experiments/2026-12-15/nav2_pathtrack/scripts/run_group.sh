#!/bin/bash
# 闭环对比实验（acceptance_15x12，静态场景，单车一次 Gazebo 会话连跑 N 轮）
# 用法: bash scripts/run_group.sh <baseline|pp_raw|pp_bspline> [runs]
#   baseline   : 仓库原参数，RPP + 默认行为树（不平滑），参考路径 /plan
#   pp_raw     : 纯跟踪 + 默认行为树（不平滑），参考路径 /pathtrack/active_path
#   pp_bspline : 纯跟踪 + B 样条平滑行为树，参考路径 /pathtrack/active_path
set -o pipefail

TAG=${1:?baseline|pp_raw|pp_bspline}
RUNS=${2:-5}

ROOT=/home/hhf/bishe/2026-12-15/nav2_pathtrack
WS=/home/hhf/bishe/diff-robot-navigation
PKG=$WS/src/diffbot_nav
OVERLAY=$ROOT/ws
EXTRA_LIB=/home/hhf/bishe/2026-11-21/nav-bringup/work/ros-extra-lib

case "$TAG" in
  baseline)   DOMAIN=52; PORT=11465
              PARAMS=$PKG/config/nav2_params.yaml
              REF=/plan; LABEL="RPP 基线" ;;
  pp_raw)     DOMAIN=53; PORT=11466
              PARAMS=$ROOT/config/nav2_pp_raw.yaml
              REF=/pathtrack/active_path; LABEL="纯跟踪(原始路径)" ;;
  pp_bspline) DOMAIN=54; PORT=11467
              PARAMS=$ROOT/config/nav2_pathtrack.yaml
              REF=/pathtrack/active_path; LABEL="纯跟踪+B样条" ;;
  *) echo "未知组 $TAG"; exit 1 ;;
esac

WORLD=$PKG/worlds/acceptance_15x12.world
MAP=$PKG/maps/acceptance_15x12.yaml
START="-6.75 -3.00 1.5708"
GOAL="6.30 1.20 1.5708"

CSV=$ROOT/data/${TAG}/run
OUT=$ROOT/results/raw/${TAG}.json
LOG=$ROOT/logs/${TAG}_launch.log
SNAP=$ROOT/logs/${TAG}_param_snapshot.txt
PROGRESS=$ROOT/progress.md

[ -f "$PARAMS" ] || { echo "缺参数文件 $PARAMS"; exit 1; }
[ -f "$OVERLAY/install/setup.bash" ] || { echo "缺叠加层 install，先跑 scripts/build.sh"; exit 1; }
if pgrep -a gzserver >/dev/null; then
  echo "存在冲突 gzserver，先退出："; pgrep -a gzserver; exit 1
fi
if ss -ltn "( sport = :$PORT )" | grep -q LISTEN; then
  echo "端口 $PORT 被占用"; exit 1
fi

export PYTHONDONTWRITEBYTECODE=1
export GAZEBO_MODEL_DATABASE_URI=""
export HOME=/home/hhf/bishe/2026-12-14/gz_home
export ROS_HOME=$HOME/.ros
export ROS_LOG_DIR=$ROOT/logs/roslog_$TAG
mkdir -p "$HOME" "$ROS_LOG_DIR" "$ROOT/data/$TAG" "$ROOT/results/raw" "$ROOT/logs"

source /usr/share/gazebo/setup.sh
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
source $OVERLAY/install/setup.bash
export LD_LIBRARY_PATH=$OVERLAY/install/pathtrack_nav2/lib:$EXTRA_LIB:$LD_LIBRARY_PATH

export ROS_DOMAIN_ID=$DOMAIN
export GAZEBO_MASTER_URI=http://localhost:$PORT

# 清掉本域可能残留的 ros2 CLI 守护进程（会把上一轮被 SIGKILL 的节点图缓存下来）
timeout 15 ros2 daemon stop >/dev/null 2>&1 || true

echo "START $(date '+%F %T') tag=$TAG domain=$DOMAIN port=$PORT params=$PARAMS"
setsid ros2 launch diffbot_nav nav.launch.py use_sim:=true use_sim_time:=true \
    gui:=false world:=$WORLD map:=$MAP params_file:=$PARAMS \
    > "$LOG" 2>&1 &
LAUNCH_PID=$!
trap "kill -9 -- -$LAUNCH_PID 2>/dev/null" EXIT

# 1) 以 launch 日志为判据：定位栈与导航栈都激活（不依赖 DDS 节点图缓存）
ACT=0
for i in $(seq 1 180); do
  if [ "$(grep -c 'Managed nodes are active' "$LOG" 2>/dev/null)" -ge 2 ]; then
    ACT=1; echo "both lifecycle managers active after $((i*2)) s"; break
  fi
  if grep -q "Failed to activate\|Failed to change state" "$LOG" 2>/dev/null; then
    break
  fi
  sleep 2
done
if [ "$ACT" -ne 1 ]; then
  echo "ERROR: 导航/定位栈未激活"
  grep -E "lifecycle_manager|Failed|ERROR|Created (controller|smoother)" "$LOG" | tail -25
  kill -9 -- -$LAUNCH_PID 2>/dev/null; exit 4
fi
pgrep -x gzserver >/dev/null || { echo "ERROR: gzserver 不在"; exit 4; }

# 2) 话题与服务就绪（--no-daemon 直连 DDS）
READY=0
for i in $(seq 1 90); do
  if timeout 15 ros2 topic list --no-daemon 2>/dev/null | grep -q "^/map$" && \
     timeout 15 ros2 topic list --no-daemon 2>/dev/null | grep -q "^/scan$" && \
     timeout 15 ros2 service list --no-daemon 2>/dev/null | grep -q "map_server/get_state"; then
    READY=1; echo "topics+services ready after $((i*2)) s"; break
  fi
  sleep 2
done
if [ "$READY" -ne 1 ]; then
  echo "ERROR: /map /scan 或 map_server/get_state 未就绪（DDS 发现失败）"
  kill -9 -- -$LAUNCH_PID 2>/dev/null; exit 3
fi
sleep 5

# 3) 记录实际生效的插件与关键参数（查询失败重试，不作为失败判据）
{
  echo "== tag=$TAG params=$PARAMS"
  echo "== $(timeout 20 ros2 lifecycle get --no-daemon /controller_server 2>&1)"
  echo "== $(timeout 20 ros2 lifecycle get --no-daemon /smoother_server 2>&1)"
  for k in FollowPath.plugin FollowPath.desired_linear_vel FollowPath.lookahead_base \
           FollowPath.lookahead_gain FollowPath.lookahead_max FollowPath.max_curvature \
           FollowPath.goal_align_dist; do
    v=""
    for n in $(seq 1 8); do
      v=$(timeout 20 ros2 param get --no-daemon /controller_server "$k" 2>&1 | tail -1)
      case "$v" in *"Node not found"*|"") sleep 3 ;; *) break ;; esac
    done
    printf "%-45s %s\n" "$k" "$v"
  done
  for k in smoother_plugins bspline_smoother.plugin bspline_smoother.max_curvature \
           bspline_smoother.max_deviation bspline_smoother.control_step; do
    v=""
    for n in $(seq 1 8); do
      v=$(timeout 20 ros2 param get --no-daemon /smoother_server "$k" 2>&1 | tail -1)
      case "$v" in *"Node not found"*|"") sleep 3 ;; *) break ;; esac
    done
    printf "%-45s %s\n" "$k" "$v"
  done
  echo "-- bt xml"
  timeout 20 ros2 param get --no-daemon /bt_navigator default_nav_to_pose_bt_xml 2>&1
} | tee "$SNAP"
grep -Ei "Created (smoother|controller)|PurePursuit|BSpline|Failed to load|exception" "$LOG" | tail -10

# 三组统一口径：每轮用 ComputePathToPose 拉一次起点→终点的固定参考路线，
# 全程以它为基准算 e_y / e_theta（baseline 的 /plan 话题会被 BT 截断成 0.1m 级，不可用）
EXTRA_ARGS="--fixed-ref"

timeout 1900 python3 "$ROOT/tools/nav_test_pt.py" \
    --start $START --goal $GOAL --runs "$RUNS" \
    --csv "$CSV" --out "$OUT" --timeout 240 \
    --ref-topic "$REF" --progress "$PROGRESS" --label "$LABEL" \
    $EXTRA_ARGS 2>&1 | tee -a "$LOG"
NAV_RC=$?
echo "END $(date '+%F %T') nav_rc=$NAV_RC"

kill -- -$LAUNCH_PID 2>/dev/null
sleep 3
kill -9 -- -$LAUNCH_PID 2>/dev/null
for i in $(seq 1 60); do
  ss -ltn "( sport = :$PORT )" | grep -q LISTEN || break
  sleep 1
done
pkill -9 -f "acceptance_15x12.world" 2>/dev/null
exit $NAV_RC
