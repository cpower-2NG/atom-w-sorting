#!/usr/bin/env bash
# PC2 上离线自检：不碰 DDS/相机/机器人。
# 用法：bash ~/atom_ctrl/selfcheck.sh
set -euo pipefail
cd "$HOME/atom_ctrl"
export HOLDER_DIR="$HOME/atom_ctrl"
export ATOM_ROOT="$HOME/atom_sorting"

ATOM="$HOME/miniforge3/envs/Atom/bin/python"
CALIB="$HOME/atom_calib_clean/.venv/bin/python"
PY="$ATOM"
[ -x "$PY" ] || PY="$CALIB"
[ -x "$PY" ] || PY=python3

echo "== 0) 环境 =="
$PY -V

echo "== 1) py_compile =="
$PY -m py_compile ./*.py ./fast/*.py "$ATOM_ROOT"/atom_skill/*.py "$ATOM_ROOT"/scripts/*.py
echo "  OK"

echo "== 2) 执行器回归 =="
$PY -I -X utf8 test_task_run_pure.py | tail -2

echo "== 3) 左臂镜像 =="
$PY -I -X utf8 test_left_arm_pure.py | tail -2

echo "== 4) 新功能/闸门 =="
$PY -I -X utf8 test_new_features.py | tail -2

echo "== 5) 多瓶循环 =="
$PY -I -X utf8 sort_loop.py --selftest | tail -2

echo "== 6) 可选：fast/legacy 等价性（需要样本）=="
if [ -d "$HOME/atom_ctrl/samples/scene_125706" ]; then
  echo "  sample 存在（默认不在 PC2 部署，跳过）"
fi

echo "== 全部完成 =="
