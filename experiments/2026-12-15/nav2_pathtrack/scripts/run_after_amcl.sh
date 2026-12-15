#!/bin/bash
# 等待 AMCL 长距离实验释放仿真后，依次跑三组闭环对比并汇总。
# 用法: setsid nohup bash scripts/run_after_amcl.sh > logs/pipeline.log 2>&1 &
set -o pipefail

ROOT=/home/hhf/bishe/2026-12-15/nav2_pathtrack
LOG=$ROOT/logs/pipeline.log
mkdir -p "$ROOT/logs"

echo "===== pipeline 启动 $(date '+%F %T') =====" >> "$LOG"
# 判据：AMCL 的总调度脚本（cmdline 为相对路径 scripts/run_all.sh）或 gzserver 仍存活
while pgrep -f 'scripts/run_all.sh' >/dev/null 2>&1 || \
      pgrep -x gzserver >/dev/null 2>&1; do
  sleep 20
done
sleep 30
if pgrep -x gzserver >/dev/null 2>&1; then
  echo "AMCL 结束后仍有 gzserver，放弃自动开跑 $(date '+%F %T')" >> "$LOG"
  exit 2
fi
echo "===== 仿真空闲，开跑 $(date '+%F %T') =====" >> "$LOG"

for tag in baseline pp_raw pp_bspline; do
  echo "----- $tag 开始 $(date '+%F %T') -----" >> "$LOG"
  bash "$ROOT/scripts/run_group.sh" "$tag" 5 >> "$LOG" 2>&1
  RC=$?
  echo "----- $tag rc=$RC $(date '+%F %T') -----" >> "$LOG"
  if [ ! -f "$ROOT/results/raw/$tag.json" ]; then
    echo "$tag 未产出结果，终止后续组" >> "$LOG"
    exit 3
  fi
  if [ "$RC" -ge 2 ]; then
    echo "$tag 启动失败（rc=$RC），终止后续组" >> "$LOG"
    exit 4
  fi
  sleep 15
done

python3 "$ROOT/tools/summarize.py" >> "$LOG" 2>&1
echo "===== pipeline 完成 $(date '+%F %T') =====" >> "$LOG"
