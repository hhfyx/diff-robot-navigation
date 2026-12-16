#!/bin/bash
# 图3-3：Cartographer 建图 + RViz 截图（行驶中抓两帧）
set -e
cd /home/hhf/bishe/2026-12-15/figs/work
source env.sh
OUT=$PWD/shots/carto
bash stop_all.sh >/dev/null 2>&1 || true
rm -rf gz_home "$OUT"; mkdir -p "$OUT"
export HOME=$PWD/gz_home

setsid ros2 launch diffbot_bringup mapping_cartographer.launch.py \
    use_sim:=true use_sim_time:=true gui:=false use_ros2_control:=true \
    world:=$PWD/acceptance_fig.world \
    > logs_carto_launch.log 2>&1 < /dev/null &
for i in $(seq 1 30); do
    sleep 3
    grep -q "Successfully spawned entity" logs_carto_launch.log 2>/dev/null && break
done
sleep 8

export QT_SCALE_FACTOR=1 QT_ENABLE_HIGHDPI_SCALING=0
setsid rviz2 -d "$PWD/carto.rviz" --ros-args -p use_sim_time:=true > logs_carto_rviz.log 2>&1 < /dev/null &
sleep 14

setsid python3 drive_route.py --route "0,0 0,-4.6 -2.6,-4.6 -2.6,4.4 0,4.4 0,0" \
    > logs_carto_drive.log 2>&1 < /dev/null &
sleep 26
python3 winfocus.py RViz >/dev/null 2>&1 || true
python3 shot.py --title RViz --out "$OUT/rv_a_raw.png"
sleep 9
python3 shot.py --title RViz --out "$OUT/rv_b_raw.png"
echo "captured"
