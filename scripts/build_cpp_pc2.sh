#!/usr/bin/env bash
# 在 PC2 上编译 C++ IK 热核并跑基准（可选；不碰机器人）。
# 用法：bash scripts/build_cpp_pc2.sh [ssh别名]
set -euo pipefail
HOST=${1:-dobot-pc2}
PYA='$HOME/miniforge3/envs/Atom/bin/python'

echo "== 安装 ziglang（若已装会跳过）=="
ssh "$HOST" "$PYA -m pip install -q ziglang || true"

echo "== 编译 =="
ssh "$HOST" "cd ~/atom_ctrl && $PYA cpp/build.py"

echo "== 基准 =="
ssh "$HOST" "cd ~/atom_ctrl && ATOM_ROOT=\$HOME/atom_sorting $PYA - <<'PY'
from fast.cpp_ik import cpp_available, benchmark
print('cpp_available:', cpp_available())
print(benchmark())
PY"

echo "== 文件 =="
ssh "$HOST" "ls -lh ~/atom_ctrl/cpp/build/"

cat <<'EOT'

编译完成。首次使用先跑等价性（需要采集）：
  python plan_task_fast.py --algo cpp --offline --capture-dir <cap> --out /tmp/cpp ...
  或 bash scripts/offline_plan_smoke.sh（把 --algo fast 换成 cpp 再跑一轮）
EOT
