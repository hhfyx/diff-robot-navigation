#!/bin/bash
# 图2-2：启动 AMCL 定位栈，跑 view_frames 生成完整 TF 树并转 PNG
set -e
cd /home/hhf/bishe/2026-12-15/figs/work
source env.sh
WS=/home/hhf/bishe/diff-robot-navigation
OUT=$PWD/shots/tf
bash stop_all.sh >/dev/null 2>&1 || true
rm -rf gz_home "$OUT"; mkdir -p "$OUT"
export HOME=$PWD/gz_home

setsid ros2 launch diffbot_bringup localization.launch.py \
    use_sim:=true use_sim_time:=true gui:=false use_ros2_control:=true \
    world:=$PWD/acceptance_fig.world \
    map:=$WS/src/diffbot_nav/maps/acceptance_15x12.yaml \
    > logs_tf_launch.log 2>&1 < /dev/null &
for i in $(seq 1 30); do
    sleep 3
    grep -q "Successfully spawned entity" logs_tf_launch.log 2>/dev/null && break
done
sleep 8

ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}" \
    > logs_tf_initialpose.log 2>&1
sleep 5

cd "$OUT"
ros2 run tf2_tools view_frames > view_frames.log 2>&1
ls -la
GV=$(ls frames_*.gv | tail -1)
dot -Tpng -Gdpi=200 "$GV" -o "$PWD/tf_tree.png"
python3 - <<'EOF'
from PIL import Image
im = Image.open("tf_tree.png")
print("tf_tree.png", im.size)
EOF
