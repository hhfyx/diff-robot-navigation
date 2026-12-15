#!/bin/bash
# 长距离动态场景 AMCL 对照采集（单场景 × 单配置 × N 轮）。
# 用法: bash scripts/run_group.sh <classroom|restaurant> <default|beam_tuned> [runs] [first]
#   first>1 表示断点续做：从第 first 轮开始，已有轮次结果会按轮次合并保留
# 产物全部落在 2026-12-15/amcl_longrange/，仓库文件零改动。
set -o pipefail

SCENE=${1:?classroom|restaurant}
CONFIG=${2:?default|beam_tuned}
RUNS=${3:-10}
FIRST=${4:-1}

ROOT=/home/hhf/bishe/2026-12-15/amcl_longrange
WS=/home/hhf/bishe/diff-robot-navigation
PKG=$WS/src/diffbot_nav
CTRL=/home/hhf/bishe/2026-12-14/ctrl_ws
EXTRA_LIB=/home/hhf/bishe/2026-11-21/nav-bringup/work/ros-extra-lib

# 每组独立域号 + Gazebo 端口：避开 42/43/44/45/47 残留，也避免同域 FastRTPS
# 共享内存段跨组复用导致发现变慢（2026-12-15 复现过 planner_server 卡在 Configure）
case "${SCENE}_${CONFIG}" in
  classroom_default)   DOMAIN=48; PORT=11461 ;;
  classroom_beam_tuned) DOMAIN=49; PORT=11462 ;;
  restaurant_default)  DOMAIN=50; PORT=11463 ;;
  restaurant_beam_tuned) DOMAIN=51; PORT=11464 ;;
  *) echo "未知组合 ${SCENE}_${CONFIG}"; exit 1 ;;
esac

PARAMS=$ROOT/params/nav2_${CONFIG}.yaml
CSV=$ROOT/data/${SCENE}_${CONFIG}/run
OUT=$ROOT/results/raw/${SCENE}_${CONFIG}_runs.json
LOG=$ROOT/logs/${SCENE}_${CONFIG}_launch.log
PDLOG=$ROOT/logs/${SCENE}_${CONFIG}_person.log
FURNLOG=$ROOT/logs/${SCENE}_${CONFIG}_furn.log
SNAP=$ROOT/logs/${SCENE}_${CONFIG}_param_snapshot.txt
PROGRESS=$ROOT/logs/progress.md

case $SCENE in
  restaurant) WORLD=$PKG/worlds/restaurant.world
              MAP=$PKG/scenes/restaurant/map/restaurant.yaml
              START=(-6.40 1.90 0.0); GOAL=(5.30 3.90 1.5708)
              START_XY="-6.40 1.90"
              PEOPLE="person_a,person_b,person_c"
              GEO=$PKG/scenes/restaurant/geometry.json
              LABEL="餐厅" ;;
  classroom)  WORLD=$PKG/worlds/classroom.world
              MAP=$PKG/scenes/classroom/map/classroom.yaml
              START=(-5.40 0.0 0.0); GOAL=(5.40 0.0 0.0)
              START_XY="-5.40 0.0"
              PEOPLE="student_main,student_rear"
              GEO=$PKG/scenes/classroom/geometry.json
              LABEL="教室" ;;
  *) echo "未知场景 $SCENE"; exit 1 ;;
esac

[ -f "$PARAMS" ] || { echo "缺参数文件 $PARAMS"; exit 1; }
if pgrep -a gzserver >/dev/null; then
  echo "存在冲突 gzserver，先退出："; pgrep -a gzserver; exit 1
fi
if ss -ltn "( sport = :$PORT )" | grep -q LISTEN; then
  echo "端口 $PORT 被占用，退出"; exit 1
fi

export PYTHONDONTWRITEBYTECODE=1
export GAZEBO_MODEL_DATABASE_URI=""
export HOME=/home/hhf/bishe/2026-12-14/gz_home
export ROS_HOME=$HOME/.ros
export ROS_LOG_DIR=$ROOT/logs/roslog
mkdir -p "$HOME" "$ROS_LOG_DIR" "$ROOT/data/${SCENE}_${CONFIG}" \
         "$ROOT/results/raw" "$ROOT/logs"

source /usr/share/gazebo/setup.sh
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
# 控制器插件（闩锁 V3）与 EKF 缺失库，均为仓库外叠加
source $CTRL/install/setup.bash
export LD_LIBRARY_PATH=$CTRL/install/latched_goal_shim/lib:$EXTRA_LIB:$LD_LIBRARY_PATH

export ROS_DOMAIN_ID=$DOMAIN
export GAZEBO_MASTER_URI=http://localhost:$PORT

# 清掉本域可能残留的 ros2 CLI 守护进程：它会把上一轮被 SIGKILL 的节点图缓存下来，
# 导致 param/lifecycle 查询报 "Node not found"（2026-12-15 实测）
timeout 15 ros2 daemon stop >/dev/null 2>&1 || true

echo "START $(date '+%F %T') scene=$SCENE config=$CONFIG domain=$DOMAIN port=$PORT runs=$RUNS"
setsid ros2 launch diffbot_nav nav.launch.py use_sim:=true use_sim_time:=true \
    gui:=false world:=$WORLD map:=$MAP params_file:=$PARAMS \
    > "$LOG" 2>&1 &
LAUNCH_PID=$!
trap "kill -9 -- -$LAUNCH_PID 2>/dev/null" EXIT

# 1) 以 launch 日志为判据：定位栈与导航栈都报 active（不依赖 DDS 节点图缓存）
ACT_LOG=0
for i in $(seq 1 120); do
  if [ "$(grep -c 'Managed nodes are active' "$LOG" 2>/dev/null)" -ge 2 ]; then
    ACT_LOG=1; echo "both lifecycle managers active after $((i*2)) s"; break
  fi
  if grep -q "Failed to activate\|Failed to change state" "$LOG" 2>/dev/null; then
    break
  fi
  sleep 2
done
if [ "$ACT_LOG" -ne 1 ]; then
  echo "ERROR: 导航/定位栈未激活（6 min 内未见两次 'Managed nodes are active'）"
  grep -E "lifecycle_manager|Failed|ERROR" "$LOG" | tail -20
  kill -9 -- -$LAUNCH_PID 2>/dev/null; exit 4
fi
pgrep -x gzserver >/dev/null || { echo "ERROR: gzserver 不在"; exit 4; }

# 2) 话题与服务就绪（--no-daemon 直接走 DDS，避免守护进程缓存）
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

# 3) AMCL 参数快照：证明实际生效的是本组配置（查询失败重试，不作为失败判据）
{
  echo "== scene=$SCENE config=$CONFIG params=$PARAMS"
  echo "== $(timeout 20 ros2 lifecycle get --no-daemon /amcl 2>&1)"
  for p in laser_model_type alpha1 alpha3 do_beamskip min_particles \
           max_particles update_min_d recovery_alpha_slow; do
    v=""
    for k in $(seq 1 8); do
      v=$(timeout 20 ros2 param get --no-daemon /amcl "$p" 2>&1 | tail -1)
      case "$v" in
        *"Node not found"*|"") sleep 3 ;;
        *) break ;;
      esac
    done
    printf "%-20s %s\n" "$p" "$v"
  done
  echo "== bt_navigator: $(timeout 20 ros2 lifecycle get --no-daemon /bt_navigator 2>&1)"
} | tee "$SNAP"

# 4) 动态元素：随机行人（seed=42）+ 每轮复位的家具挪位
python3 $PKG/scenes/person_driver.py --scene "$SCENE" --names "$PEOPLE" --seed 42 \
    > "$PDLOG" 2>&1 &
PD_PID=$!
python3 /home/hhf/bishe/2026-12-14/work/furniture_driver.py --geo "$GEO" \
    --start $START_XY --model diff_chassis > "$FURNLOG" 2>&1 &
FURN_PID=$!
echo "person_driver pid $PD_PID, furniture_driver pid $FURN_PID"
sleep 3

# 5) N 轮导航
timeout $((RUNS * 300 + 900)) python3 $ROOT/scripts/nav_longrange.py \
    --config "$CONFIG" \
    --start ${START[@]} --goal ${GOAL[@]} --runs "$RUNS" --first "$FIRST" \
    --csv $CSV --out $OUT --timeout 240 \
    --progress "$PROGRESS" --label "${LABEL}/${CONFIG}" \
    --truth-xy-tol 0.25 --truth-yaw-tol 15.0
NAV_RC=$?
echo "END $(date '+%F %T') nav_rc=$NAV_RC"

kill -9 $PD_PID $FURN_PID 2>/dev/null
kill -- -$LAUNCH_PID 2>/dev/null
sleep 3
kill -9 -- -$LAUNCH_PID 2>/dev/null
for i in $(seq 1 60); do
  ss -ltn | grep -q ":$PORT " || break
  sleep 1
done
pkill -9 -f "$(basename $WORLD)" 2>/dev/null
sleep 2
if pgrep -a gzserver >/dev/null; then
  echo "WARN: 仍有 gzserver 残留："; pgrep -a gzserver
else
  echo "gzserver clean"
fi
exit $NAV_RC
