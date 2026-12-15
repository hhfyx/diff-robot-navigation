#!/bin/bash
# 全量调度：教室/餐厅 × default/beam_tuned × 10 轮，串行执行后统一分析。
# 每组独立域号与端口，启动失败（返回码 ≥2 或未产出 json）自动重试一次。
ROOT=/home/hhf/bishe/2026-12-15/amcl_longrange
RUNS=${1:-10}
MASTER=$ROOT/logs/run_all.log

echo "===== 全量开始 $(date '+%F %T') runs=$RUNS =====" | tee -a "$MASTER"
for grp in "classroom default" "classroom beam_tuned" \
           "restaurant default" "restaurant beam_tuned"; do
  set -- $grp
  SCENE=$1; CONFIG=$2
  OUT=$ROOT/results/raw/${SCENE}_${CONFIG}_runs.json
  for attempt in 1 2; do
    echo "----- $SCENE/$CONFIG attempt $attempt $(date '+%F %T') -----" | tee -a "$MASTER"
    bash $ROOT/scripts/run_group.sh "$SCENE" "$CONFIG" "$RUNS" \
        2>&1 | tee -a "$MASTER"
    RC=${PIPESTATUS[0]}
    echo "----- $SCENE/$CONFIG attempt $attempt rc=$RC $(date '+%F %T') -----" | tee -a "$MASTER"
    if [ -f "$OUT" ]; then
      break
    fi
    if [ "$RC" -lt 2 ]; then
      break          # 采集脚本自身失败（非启动问题），不重试
    fi
    echo "启动失败，清理后重试" | tee -a "$MASTER"
    sleep 15
  done
  sleep 10
done

echo "===== 全部分组结束，开始分析 $(date '+%F %T') =====" | tee -a "$MASTER"
python3 $ROOT/scripts/analyze_longrange.py 2>&1 | tee -a "$MASTER"
echo "===== 完成 $(date '+%F %T') =====" | tee -a "$MASTER"
