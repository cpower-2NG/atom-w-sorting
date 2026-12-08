#!/usr/bin/env bash
# 本地（开发机）离线自检：不碰 DDS/相机/机器人。
# 用法：bash scripts/selfcheck.sh
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
export HOLDER_DIR="$ROOT/runtime/atom_ctrl"
export ATOM_ROOT="$ROOT/runtime/atom_sorting"
PY=${PY:-python}

echo "== 1) py_compile =="
$PY -m py_compile \
  "$HOLDER_DIR"/*.py "$HOLDER_DIR"/fast/*.py \
  "$ATOM_ROOT"/atom_skill/*.py "$ATOM_ROOT"/scripts/*.py \
  "$ROOT"/runtime/atom_calib_clean/atom_skill/*.py \
  "$ROOT"/runtime/atom_calib_clean/atom_skill/tools/*.py
echo "  OK"

echo "== 2) 执行器回归 =="
$PY -I -X utf8 "$HOLDER_DIR/test_task_run_pure.py" | tail -2

echo "== 3) 左臂镜像 =="
$PY -I -X utf8 "$HOLDER_DIR/test_left_arm_pure.py" | tail -2

echo "== 4) 新功能/闸门 =="
$PY -I -X utf8 "$HOLDER_DIR/test_new_features.py" | tail -2

echo "== 5) 多瓶循环 =="
$PY -I -X utf8 "$HOLDER_DIR/sort_loop.py" --selftest | tail -2

echo "== 全部完成 =="
