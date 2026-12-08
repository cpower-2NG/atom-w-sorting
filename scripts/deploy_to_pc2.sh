#!/usr/bin/env bash
# 部署本仓库到 PC2（只复制/校验/离线自检；不连 DDS、不碰机器人、不切 FSM、不重启保持器）。
#
# 用法（开发机，仓库根目录）：
#   bash scripts/deploy_to_pc2.sh
#   WITH_MODELS=1 bash scripts/deploy_to_pc2.sh          # 加传 YOLO 权重（22 MB）
#   WITH_MESHES=1 bash scripts/deploy_to_pc2.sh          # 加传 URDF + 网格（31 MB）
#   WITH_SAMPLES=1 bash scripts/deploy_to_pc2.sh         # 加传离线样本（2 MB）
#   WITH_GAINS=1  bash scripts/deploy_to_pc2.sh          # 安装拆分刚度（自动备份）
#   HOST=dobot-pc2 bash scripts/deploy_to_pc2.sh
#
# 注意：
#   - 不会删除 PC2 上已有的 plans/logs；不会覆盖 calibration.yaml 的备份策略由你决定。
#   - 增益安装后必须重启保持器（先 LB+A 回阻尼），本脚本绝不重启进程。
set -euo pipefail

HOST=${HOST:-dobot-pc2}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
RUNTIME="$ROOT/runtime"
WITH_MODELS=${WITH_MODELS:-0}
WITH_MESHES=${WITH_MESHES:-0}
WITH_SAMPLES=${WITH_SAMPLES:-0}
WITH_GAINS=${WITH_GAINS:-0}

echo "== 0) 检查 =="
for d in atom_ctrl atom_sorting atom_calib_clean; do
    [ -d "$RUNTIME/$d" ] || { echo "缺少 $RUNTIME/$d"; exit 2; }
done
ssh -o BatchMode=yes -o ConnectTimeout=8 "$HOST" 'echo OK' >/dev/null
echo "  SSH OK: $HOST"

echo "== 1) 传输代码（atom_ctrl / atom_sorting / atom_calib_clean）=="
tar -C "$RUNTIME" -czf - atom_ctrl atom_sorting atom_calib_clean \
    | ssh "$HOST" 'tar -xzf - -C ~'
echo "  完成"

if [ "$WITH_MODELS" = "1" ]; then
    echo "== 1b) 传输 vision_test（模型）=="
    tar -C "$RUNTIME" -czf - vision_test | ssh "$HOST" 'tar -xzf - -C ~'
fi
if [ "$WITH_MESHES" = "1" ]; then
    echo "== 1c) 传输 URDF/网格 =="
    tar -C "$RUNTIME" -czf - atom-w-p2 atom-w-p2.urdf atom-w-p2-local.urdf \
        | ssh "$HOST" 'tar -xzf - -C ~'
fi
if [ "$WITH_SAMPLES" = "1" ]; then
    echo "== 1d) 传输离线样本 =="
    tar -C "$ROOT" -czf - samples | ssh "$HOST" 'tar -xzf - -C ~/atom_ctrl'
fi

echo "== 2) md5 校验（核心文件）=="
FILES="atom_ctrl/plan_task.py atom_ctrl/plan_task_cross_shift.py atom_ctrl/plan_task_fast.py \
atom_ctrl/fast/plan_task_impl.py atom_ctrl/task_run.py atom_ctrl/task_run_dual.py \
atom_ctrl/plan_dual.py atom_ctrl/ctrl_hold.py atom_ctrl/hold_cmd.py \
atom_ctrl/sdk_limits.py atom_ctrl/sort_loop.py atom_ctrl/sort_loop_dual.py \
atom_calib_clean/atom_skill/tools/hand_ctl.py"
bad=0
for rel in $FILES; do
    L=$(md5sum "$RUNTIME/$rel" | awk '{print $1}')
    R=$(ssh "$HOST" "md5sum ~/$rel 2>/dev/null | awk '{print \$1}'" || true)
    if [ "$L" != "$R" ]; then
        echo "  MISMATCH $rel local=$L remote=${R:-missing}"
        bad=1
    else
        echo "  OK $rel $L"
    fi
done
[ "$bad" = 0 ] || { echo "!! 校验失败，停止（未做任何机器人操作）"; exit 3; }

echo "== 3) 远程语法检查（Atom + calib 两个环境）=="
ATOM_PY='$HOME/miniforge3/envs/Atom/bin/python'
CALIB_PY='$HOME/atom_calib_clean/.venv/bin/python'
ssh "$HOST" 'set -e; cd ~/atom_ctrl
  if [ -x "$HOME/miniforge3/envs/Atom/bin/python" ]; then
    "$HOME/miniforge3/envs/Atom/bin/python" -m py_compile plan_task.py plan_task_cross_shift.py task_run.py ctrl_hold.py plan_dual.py task_run_dual.py sdk_limits.py sort_loop.py sort_loop_dual.py fast/*.py
    echo "  compile OK: Atom"
  else
    echo "  (skip missing Atom python)"
  fi
  if [ -x "$HOME/atom_calib_clean/.venv/bin/python" ]; then
    "$HOME/atom_calib_clean/.venv/bin/python" -m py_compile plan_task.py task_run.py ctrl_hold.py plan_dual.py task_run_dual.py
    echo "  compile OK: calib"
  else
    echo "  (skip missing calib python)"
  fi'

echo "== 4) 远程离线自检（纯离线，不碰 DDS/相机/机器人）=="
OUT=$(ssh "$HOST" "set -o pipefail; cd ~/atom_ctrl && export HOLDER_DIR=\$HOME/atom_ctrl ATOM_ROOT=\$HOME/atom_sorting; \
  if $CALIB_PY -I -X utf8 test_task_run_pure.py 2>&1 | tail -3; then :; else \
    $ATOM_PY -I -X utf8 test_task_run_pure.py 2>&1 | tail -3; fi") || { echo "$OUT"; echo "!! test_task_run_pure 失败"; exit 4; }
echo "$OUT"
N_ALL=$(echo "$OUT" | sed -n 's/.*合计 \([0-9][0-9]*\) 项，通过 \([0-9][0-9]*\)，失败 \([0-9][0-9]*\).*/\1/p' | tail -1)
N_OK=$(echo "$OUT" | sed -n 's/.*合计 \([0-9][0-9]*\) 项，通过 \([0-9][0-9]*\)，失败 \([0-9][0-9]*\).*/\2/p' | tail -1)
N_BAD=$(echo "$OUT" | sed -n 's/.*合计 \([0-9][0-9]*\) 项，通过 \([0-9][0-9]*\)，失败 \([0-9][0-9]*\).*/\3/p' | tail -1)
if [ -z "$N_ALL" ] || [ "$N_OK" != "$N_ALL" ] || [ "$N_BAD" != "0" ]; then
    echo "!! 自检未全过（合计=${N_ALL:-?} 通过=${N_OK:-?} 失败=${N_BAD:-?}）"; exit 4
fi
echo "   执行器回归：$N_OK/$N_ALL"

for suite in "test_left_arm_pure.py" "test_new_features.py" "sort_loop.py --selftest"; do
    ssh "$HOST" "cd ~/atom_ctrl && export HOLDER_DIR=\$HOME/atom_ctrl ATOM_ROOT=\$HOME/atom_sorting; \
      $ATOM_PY -I -X utf8 $suite 2>&1 | tail -2" \
      && echo "   [OK] $suite" || { echo "!! 失败：$suite"; exit 4; }
done

echo "== 5) 记录部署结果 =="
ssh "$HOST" "cd ~ && { echo 'deployed_at: '\$(date '+%F %T'); echo 'repo: atom_w_sorting 2026-12-04'; md5sum $FILES 2>/dev/null; } > ~/atom_ctrl/deploy_ok.txt && tail -5 ~/atom_ctrl/deploy_ok.txt"

if [ "$WITH_GAINS" = "1" ]; then
    echo "== 6) 安装拆分刚度（备份原文件）=="
    bash "$ROOT/scripts/apply_arm_gains.sh" "$HOST"
fi

cat <<'EOT'

部署完成。
下一步（现场）：
  1) 手柄 LB+A 回阻尼；托住头；确认 lift 0/3 LOCKED
  2) ctrl_hold.py start（FSM=1 先起流）
  3) 手柄 LT+RT 进调试
  4) task_run.py --hand-check [--arm left]
  5) 现场规划 -> plan_review -> dry-run -> --go --stop-after insert
详见 docs/01_quickstart.md。部署本身没有让机器人动。
EOT
