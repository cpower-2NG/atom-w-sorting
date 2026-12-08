#!/usr/bin/env bash
# PC2 双臂“一次观察→规划→dry-run→（可选）执行”。
# 用法：
#   MODE=natural bash ~/atom_ctrl/bin/run_dual.sh
#   MODE=cross   bash ~/atom_ctrl/bin/run_dual.sh
#   GO=1 MODE=natural bash ~/atom_ctrl/bin/run_dual.sh
# 默认只规划+dry-run，不发送运动指令。
set -euo pipefail
HOME_DIR=${HOME:-/home/dobotpc2}
MODE=${MODE:-natural}
SPEED=${SPEED:-6}
TRANSIT=${TRANSIT:-12}
GO=${GO:-0}
PYA=${PYA:-$HOME_DIR/miniforge3/envs/Atom/bin/python}
PY=${PY:-$HOME_DIR/atom_calib_clean/.venv/bin/python}
OUT=${OUT:-$HOME_DIR/atom_ctrl/plans/dual_$(date +%H%M%S)}

if [ "$MODE" = "cross" ]; then
  echo "== 跨放规划（绿右→蓝、橙左→红；6/12）=="
  $PYA "$HOME_DIR/atom_ctrl/plan_dual.py" --cross-place --out "$OUT" \
    --right-offset 30,15,0 --left-offset 30,15,0 \
    --speed "$SPEED" --transit-speed "$TRANSIT" \
    --plan-args "--hover-offset 100 --hover-shift-x -20 --hover-shift-y 40 --approach-yaw-deg -10"
else
  echo "== 自然摆法（橙右→红、绿左→蓝；同时优先）=="
  $PYA "$HOME_DIR/atom_ctrl/plan_dual.py" --out "$OUT" \
    --right-offset 30,15 --left-offset 0,0 \
    --speed "$SPEED" --transit-speed "$TRANSIT"
fi

echo "== 计划摘要 =="
$PYA - "$OUT/dual_plan.json" <<'PY'
import json,sys
d=json.load(open(sys.argv[1],encoding="utf-8"))
print("mode:",d.get("mode"),"ok:",d.get("ok"),"executable:",d.get("executable"))
print("reason:",d.get("reason"))
print("right ok:",bool(d.get("right") and d["right"].get("ok")),"left ok:",bool(d.get("left") and d["left"].get("ok")))
PY

echo "== dry-run =="
$PY "$HOME_DIR/atom_ctrl/task_run_dual.py" --plan "$OUT/dual_plan.json"

if [ "$GO" = "1" ]; then
  echo "== 执行 =="
  $PY "$HOME_DIR/atom_ctrl/task_run_dual.py" --plan "$OUT/dual_plan.json" --go
else
  echo "未执行。确认后：GO=1 MODE=$MODE bash ~/atom_ctrl/bin/run_dual.sh"
fi
echo "计划：$OUT/dual_plan.json"
