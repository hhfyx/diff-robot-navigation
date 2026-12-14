#!/usr/bin/env bash
# 用 socat 造一对虚拟串口，模拟固件 50 Hz 上报 T 帧，验证 diffbot_base：
#   * /wheel/odom 的直行距离与旋转角度是否与匀速假数据一致
#   * /joint_states 的关节名与轮速量级
#
# 前置：
#   sudo apt install socat          # 本机没有 socat 时必须先装
#   在仓库根目录 colcon build 并 source install/setup.bash
#
# 用法：
#   ./src/diffbot_base/tools/verify_socat.sh
#   SOCAT=/path/to/socat ./src/diffbot_base/tools/verify_socat.sh
#   WS_SETUP=/path/to/install/setup.bash ...      # 自定义工作空间
#   VERIFY_OUT_DIR=/tmp/verify ...                # 自定义输出目录
#
# 退出码：0=通过，1=指标超差，2=环境/前置条件不满足。

set -uo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "$PKG_DIR/../.." && pwd)"
WS_SETUP="${WS_SETUP:-$REPO_ROOT/install/setup.bash}"
OUT_ROOT="${VERIFY_OUT_DIR:-$HOME/.cache/diffbot_verify}"
PARAMS_YAML="$PKG_DIR/config/diffbot_base.yaml"
SOCAT_BIN="${SOCAT:-socat}"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="$OUT_ROOT/socat_verify_$STAMP"
TMP="$(mktemp -d /tmp/diffbot_socat.XXXXXX)"
SOCAT_PID=""
FW_PID=""
NODE_PID=""

cleanup() {
  if [ -n "$NODE_PID" ] && kill -0 "$NODE_PID" 2>/dev/null; then
    # ros2 run 会再 fork 一个 serial_node 子进程，按进程组整体结束
    kill -INT -- "-$NODE_PID" 2>/dev/null || kill -INT "$NODE_PID" 2>/dev/null || true
    sleep 1
    kill -9 -- "-$NODE_PID" 2>/dev/null || kill -9 "$NODE_PID" 2>/dev/null || true
  fi
  if [ -n "$FW_PID" ] && kill -0 "$FW_PID" 2>/dev/null; then
    kill "$FW_PID" 2>/dev/null || true
  fi
  if [ -n "$SOCAT_PID" ] && kill -0 "$SOCAT_PID" 2>/dev/null; then
    kill "$SOCAT_PID" 2>/dev/null || true
  fi
  # 兜底：按虚拟串口路径清理可能逃出进程组的子进程
  for pid in $(pgrep -f "diffbot_base/lib/diffbot_base/serial_node.*${TMP}/pc" || true); do
    kill -9 "$pid" 2>/dev/null || true
  done
  for pid in $(pgrep -f "fake_firmware.py --port ${TMP}/fw" || true); do
    kill -9 "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  rm -rf "$TMP"
}
trap cleanup EXIT INT TERM

mkdir -p "$OUT"

if ! command -v "$SOCAT_BIN" >/dev/null 2>&1; then
  echo "[错误] 找不到 socat（$SOCAT_BIN）。请先 sudo apt install socat，"
  echo "       或用 SOCAT=/path/to/socat 指定。"
  exit 2
fi

if [ ! -f "$WS_SETUP" ]; then
  echo "[错误] 未找到 $WS_SETUP，请先在仓库根目录 colcon build，"
  echo "       或用 WS_SETUP=/path/to/install/setup.bash 指定。"
  exit 2
fi

# ROS 的 setup.bash 在 set -u 下会因未定义变量报错，source 期间临时关闭
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS_SETUP"
set -u

# 45 避开 42/43/44 上已有实验；只走本机回环，避免污染其他 ROS 域
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-45}"
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export PYTHONUNBUFFERED=1

echo "[1/5] socat 创建虚拟串口对 ..."
"$SOCAT_BIN" -d -d \
  pty,raw,echo=0,link="$TMP/fw" \
  pty,raw,echo=0,link="$TMP/pc" \
  >"$OUT/socat.log" 2>&1 &
SOCAT_PID=$!

for _ in $(seq 1 50); do
  if [ -e "$TMP/fw" ] && [ -e "$TMP/pc" ]; then
    break
  fi
  sleep 0.1
done
if [ ! -e "$TMP/fw" ] || [ ! -e "$TMP/pc" ]; then
  echo "[错误] socat 未创建出虚拟串口，见 $OUT/socat.log"
  exit 2
fi
echo "      固件侧=$TMP/fw  上位机侧=$TMP/pc"

echo "[2/5] 启动假固件（50 Hz 遥测）..."
read -r B_SEP R_WHEEL CPR < <(python3 -c "
import yaml
d = yaml.safe_load(open('$PARAMS_YAML'))['diffbot_base']['ros__parameters']
print(d['wheel_separation'], d['wheel_radius'], d['counts_per_rev'])
")
echo "      使用 YAML 标定参数：b=$B_SEP r=$R_WHEEL CPR=$CPR"
python3 "$PKG_DIR/tools/fake_firmware.py" \
  --port "$TMP/fw" \
  --rate 50 \
  --wheel-separation "$B_SEP" \
  --wheel-radius "$R_WHEEL" \
  --counts-per-rev "$CPR" \
  --duration 180 \
  --log "$OUT/fake_firmware_commands.log" \
  >"$OUT/fake_firmware.log" 2>&1 &
FW_PID=$!

echo "[3/5] 启动 diffbot_base ..."
setsid ros2 run diffbot_base serial_node \
  --ros-args \
  --params-file "$PARAMS_YAML" \
  -p port:="$TMP/pc" \
  >"$OUT/node.log" 2>&1 &
NODE_PID=$!

sleep 2
if ! kill -0 "$NODE_PID" 2>/dev/null; then
  echo "[错误] diffbot_base 启动失败，node.log："
  tail -30 "$OUT/node.log"
  exit 2
fi

echo "[4/5] 跑直行 5 s + 旋转 5 s 并校验 odom ..."
python3 "$PKG_DIR/tools/verify_odom.py" \
  --json-out "$OUT/verify.json" 2>&1 | tee "$OUT/verify.log"
RC=${PIPESTATUS[0]}

echo "[5/5] 结果：$OUT"
if [ "$RC" -ne 0 ]; then
  echo "--- node.log 末尾 ---"
  tail -20 "$OUT/node.log"
  echo "--- fake_firmware.log 末尾 ---"
  tail -20 "$OUT/fake_firmware.log"
fi

exit "$RC"
