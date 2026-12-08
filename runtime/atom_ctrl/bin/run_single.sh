#!/usr/bin/env bash
# PC2 单臂“规划→审查→dry-run→（可选）执行”一条龙。
# 用法：
#   ARM=right CLS=orange_bottle bash ~/atom_ctrl/bin/run_single.sh
#   ARM=left  CLS=green_bottle  OFFSET=30,15 bash ~/atom_ctrl/bin/run_single.sh
#   GO=1 STOP_AFTER=insert ARM=right CLS=orange_bottle bash ~/atom_ctrl/bin/run_single.sh
# 默认只规划+审查+dry-run，不发送任何运动指令。
set -euo pipefail
HOME_DIR=${HOME:-/home/dobotpc2}
ARM=${ARM:-right}
CLS=${CLS:-$([ "$ARM" = "left" ] && echo green_bottle || echo orange_bottle)}
OFFSET=${OFFSET:-30,15}
SPEED=${SPEED:-8}
TRANSIT=${TRANSIT:-16}
ALGO=${ALGO:-fast}
GO=${GO:-0}
STOP_AFTER=${STOP_AFTER:-insert}
PYA=${PYA:-$HOME_DIR/miniforge3/envs/Atom/bin/python}
PY=${PY:-$HOME_DIR/atom_calib_clean/.venv/bin/python}
OUT=${OUT:-$HOME_DIR/atom_ctrl/plans/$( [ "$ARM" = "left" ] && echo l_ || echo r_ )$(date +%H%M%S)}

echo "== 规划 $ARM $CLS speed=$SPEED/$TRANSIT offset=$OFFSET =="
$PYA "$HOME_DIR/atom_ctrl/plan_task_fast.py" --algo "$ALGO" --out "$OUT" \
  --arm "$ARM" --target-cls "$CLS" --speed "$SPEED" --transit-speed "$TRANSIT" \
  --grasp-offset "$OFFSET"

echo "== 审查 =="
$PYA "$HOME_DIR/atom_ctrl/plan_review.py" "$OUT/task_plan.json"

echo "== dry-run =="
$PY "$HOME_DIR/atom_ctrl/task_run.py" --plan "$OUT/task_plan.json" --arm "$ARM"

if [ "$GO" = "1" ]; then
  echo "== 执行（检查点：$STOP_AFTER）=="
  $PY "$HOME_DIR/atom_ctrl/task_run.py" --plan "$OUT/task_plan.json" --arm "$ARM" \
    --go --stop-after "$STOP_AFTER"
  echo "到检查点：现场确认后 touch /tmp/atom_task_continue；中止 touch /tmp/atom_task_abort"
else
  echo "未执行。确认后：GO=1 STOP_AFTER=insert ... 重跑，或手动 task_run.py --go --stop-after insert"
fi
echo "计划：$OUT/task_plan.json"
