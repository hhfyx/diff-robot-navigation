#!/bin/bash
# 用 Gazebo 相机传感器出图：bash shot_cam.sh <key> "<pose>" <out前缀> [无界面]
set -e
cd /home/hhf/bishe/2026-12-15/figs/work
KEY=$1; POSE=$2; OUT=$3
source env.sh
bash stop_all.sh >/dev/null 2>&1 || true
python3 prep_world.py "$KEY" >/dev/null
python3 prep_cam.py "$KEY" "$POSE" 1600 1200 1.10 >/dev/null
rm -rf gz_home
setsid bash launch_gazebo.sh "$PWD/${KEY}_cam.world" false > "logs_${KEY}_cam.log" 2>&1 < /dev/null &
for i in $(seq 1 30); do
    sleep 3
    grep -q "Successfully spawned entity" "logs_${KEY}_cam.log" 2>/dev/null && break
done
sleep 6
mkdir -p "$(dirname "$OUT")"
timeout 40 python3 save_frame.py "$OUT.png" --topic /figcam/fig_cam/image_raw --count 2 2>&1 | tail -2
echo "saved: $(ls ${OUT}*.png 2>/dev/null | tr '\n' ' ')"
