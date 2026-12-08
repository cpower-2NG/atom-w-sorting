#!/usr/bin/env bash
# 离线规划冒烟：同一采集跑 legacy 与 fast，比较计划（不碰 DDS/相机/机器人）。
# 用法（PC2）：bash scripts/offline_plan_smoke.sh [采集目录]
# 默认采集：~/atom_ctrl/samples/scene_125706（部署时 WITH_SAMPLES=1）
set -euo pipefail
CAP=${1:-$HOME/atom_ctrl/samples/scene_125706}
PYA=${PYA:-$HOME/miniforge3/envs/Atom/bin/python}
OUT=${OUT:-/tmp/atom_plan_smoke_$(date +%H%M%S)}
mkdir -p "$OUT"

[ -f "$CAP/pose.json" ] || { echo "采集不存在：$CAP"; exit 2; }

echo "== legacy =="
$PYA ~/atom_ctrl/plan_task.py --offline --capture-dir "$CAP" \
  --out "$OUT/legacy_r" --arm right --target-cls orange_bottle --speed 8 --transit-speed 16 | tail -3
echo "== fast =="
$PYA ~/atom_ctrl/plan_task_fast.py --algo fast --offline --capture-dir "$CAP" \
  --out "$OUT/fast_r" --arm right --target-cls orange_bottle --speed 8 --transit-speed 16 | tail -3
echo "== left fast =="
$PYA ~/atom_ctrl/plan_task_fast.py --algo fast --offline --capture-dir "$CAP" \
  --out "$OUT/fast_l" --arm left --target-cls green_bottle --speed 8 --transit-speed 16 | tail -3

$PYA - "$OUT" <<'PY'
import json, sys, os
out = sys.argv[1]
def load(p):
    return json.load(open(p, encoding="utf-8"))
A = load(os.path.join(out, "legacy_r", "task_plan.json"))
B = load(os.path.join(out, "fast_r", "task_plan.json"))
print("right: ok", A.get("ok"), B.get("ok"), "segments", len(A.get("segments", [])), len(B.get("segments", [])))
# 只比较会影响执行的字段；元数据/告警字段允许不同
keys = ("segments", "phases", "geometry", "waypoints", "arm")
bad = 0
for k in keys:
    if json.dumps(A.get(k), sort_keys=True, default=str) != json.dumps(B.get(k), sort_keys=True, default=str):
        print("DIFF", k); bad += 1
print("equivalence:", "PASS" if bad == 0 else "FAIL")
sys.exit(0 if bad == 0 else 3)
PY

echo "输出：$OUT"
