#!/usr/bin/env bash
# 在 PC2 本机安装本包（不需要开发机 SSH）。只做 复制 / md5 校验 / 语法检查 / 离线自检；
# 不连 DDS、不碰相机、不碰机器人、不切 FSM、不启动也不重启保持器。
#
# 用法（PC2，包根目录）：
#   bash scripts/install_on_pc2.sh
#   SKIP_TESTS=1 bash scripts/install_on_pc2.sh      # 两个 Python 环境还没装好时：只复制 + md5 校验
#   WITH_GAINS=1 bash scripts/install_on_pc2.sh      # 同时把 config/atomW_controlParams.json 装进 SDK 配置目录（自动备份原文件）
# 可覆盖：DEST=<安装根目录，默认 $HOME>   PYA=<Atom 环境 python>   PYC=<calib venv python>
#
# 安装后的位置：$DEST/atom_ctrl  $DEST/atom_sorting  $DEST/atom_calib_clean  $DEST/vision_test
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
RUNTIME="$ROOT/runtime"
DEST=${DEST:-$HOME}
PYA=${PYA:-$DEST/miniforge3/envs/Atom/bin/python}
PYC=${PYC:-$DEST/atom_calib_clean/.venv/bin/python}
SKIP_TESTS=${SKIP_TESTS:-0}
WITH_GAINS=${WITH_GAINS:-0}
PKG_LABEL='atom_w_sorting 2026-12-04 release + 参赛选手文档层（档2）'
CORE_FILES="atom_ctrl/plan_task.py atom_ctrl/plan_task_cross_shift.py atom_ctrl/plan_task_fast.py atom_ctrl/fast/plan_task_impl.py atom_ctrl/task_run.py atom_ctrl/task_run_dual.py atom_ctrl/plan_dual.py atom_ctrl/ctrl_hold.py atom_ctrl/hold_cmd.py atom_calib_clean/atom_skill/tools/hand_ctl.py"

echo "== 0) 检查 =="
for d in atom_ctrl atom_sorting atom_calib_clean vision_test; do
    [ -d "$RUNTIME/$d" ] || { echo "缺少 runtime/$d（包不完整）"; exit 2; }
done
if command -v pgrep >/dev/null 2>&1 && pgrep -f 'ctrl_hold\.py|task_run(_dual)?\.py' >/dev/null 2>&1; then
    echo "!! 检测到保持器或执行器正在运行："
    pgrep -af 'ctrl_hold\.py|task_run(_dual)?\.py' || true
    echo "   调试态（FSM=2）下覆盖或停止保持器会让上肢失去保持。"
    echo "   请先用手柄 LB+A 回阻尼态，确认上面列出的进程都已退出后再安装。"
    exit 3
fi

echo "== 1) 复制到 $DEST（覆盖同名文件；不删除 PC2 上已有的其它文件）=="
for d in atom_ctrl atom_sorting atom_calib_clean vision_test; do
    mkdir -p "$DEST/$d"
    tar -C "$RUNTIME" -cf - "$d" | tar -C "$DEST" -xf -
    chmod -R u+rwX,go+rX "$DEST/$d"
done
# 可选内容（包里有才装）：整机 URDF + 网格（仅护栏/研究工具用）、离线样本（冒烟测试用）
if [ -d "$RUNTIME/atom-w-p2" ]; then
    mkdir -p "$DEST/atom-w-p2"
    tar -C "$RUNTIME" -cf - atom-w-p2 | tar -C "$DEST" -xf -
    chmod -R u+rwX,go+rX "$DEST/atom-w-p2"
fi
for f in atom-w-p2.urdf atom-w-p2-local.urdf; do
    [ -f "$RUNTIME/$f" ] && cp "$RUNTIME/$f" "$DEST/$f" && chmod u+rw,go+r "$DEST/$f"
done
if [ -d "$ROOT/samples" ]; then
    mkdir -p "$DEST/atom_ctrl/samples"
    tar -C "$ROOT" -cf - samples | tar -C "$DEST/atom_ctrl" -xf -
    chmod -R u+rwX,go+rX "$DEST/atom_ctrl/samples"
fi
echo "   完成"

echo "== 2) md5 校验（核心文件）=="
bad=0
for rel in $CORE_FILES; do
    if [ ! -f "$DEST/$rel" ]; then echo "  MISSING $rel"; bad=1; continue; fi
    L=$(md5sum "$RUNTIME/$rel" | awk '{print $1}')
    R=$(md5sum "$DEST/$rel" | awk '{print $1}')
    if [ "$L" != "$R" ]; then echo "  MISMATCH $rel pkg=$L pc2=$R"; bad=1; else echo "  OK $rel $L"; fi
done
[ "$bad" = 0 ] || { echo "!! 校验失败，停止（未做任何机器人操作）"; exit 3; }

echo "== 3) 语法检查（Atom + calib 两个环境，存在才检查）=="
for PY in "$PYA" "$PYC"; do
    if [ -x "$PY" ]; then
        "$PY" - "$DEST/atom_ctrl" "$DEST/atom_sorting" "$DEST/atom_calib_clean" <<'PY'
import os, sys
n = 0
for root in sys.argv[1:]:
    for dp, dn, fn in os.walk(root):
        dn[:] = [d for d in dn if d != "__pycache__"]
        for f in sorted(fn):
            if f.endswith(".py"):
                p = os.path.join(dp, f)
                with open(p, encoding="utf-8") as fh:
                    compile(fh.read(), p, "exec")
                n += 1
print("  compile OK: %d files (%s)" % (n, sys.version.split()[0]))
PY
    else
        echo "  (跳过：$PY 不存在)"
    fi
done

echo "== 4) 离线自检（纯离线：不碰 DDS / 相机 / 机器人）=="
cd "$DEST/atom_ctrl"
if [ "$SKIP_TESTS" = "1" ]; then
    echo "  (SKIP_TESTS=1，跳过)"
else
    export HOLDER_DIR="$DEST/atom_ctrl" ATOM_ROOT="$DEST/atom_sorting" PYTHONDONTWRITEBYTECODE=1
    PYT="$PYC"; [ -x "$PYT" ] || PYT="$PYA"; [ -x "$PYT" ] || PYT=$(command -v python3 || true)
    [ -n "$PYT" ] || { echo "!! 找不到可用的 python（可设 PYA / PYC）"; exit 4; }
    echo "  解释器: $PYT ($("$PYT" -V 2>&1))"
    SUITES=("test_task_run_pure.py" "test_left_arm_pure.py" "test_new_features.py" "sort_loop.py --selftest")
    for suite in "${SUITES[@]}"; do
        # shellcheck disable=SC2086  （sort_loop 需要带上 --selftest）
        OUT=$("$PYT" -I -X utf8 $suite 2>&1) || { echo "$OUT" | tail -15; echo "!! 运行失败：$suite"; exit 4; }
        LAST=$(echo "$OUT" | tail -1)
        N=$(echo "$LAST" | sed -n 's/.*合计 \([0-9][0-9]*\) 项.*/\1/p')
        P=$(echo "$LAST" | sed -n 's/.*通过 \([0-9][0-9]*\).*/\1/p')
        F=$(echo "$LAST" | sed -n 's/.*失败 \([0-9][0-9]*\).*/\1/p')
        echo "     [$suite] $LAST"
        if [ -z "$N" ] || [ -z "$F" ] || [ "$F" != "0" ] || { [ -n "$P" ] && [ "$P" != "$N" ]; }; then
            echo "$OUT" | tail -15
            echo "!! 自检未全过：$suite（合计=${N:-?} 通过=${P:-?} 失败=${F:-?}）"; exit 4
        fi
    done
fi

echo "== 5) 记录安装结果 =="
cd "$DEST" && { echo "installed_at: $(date '+%F %T')"; echo "package: $PKG_LABEL"; md5sum $CORE_FILES; } > "$DEST/atom_ctrl/deploy_ok.txt"
tail -3 "$DEST/atom_ctrl/deploy_ok.txt"

if [ "$WITH_GAINS" = "1" ]; then
    echo "== 6) 安装拆分刚度（肩/肘 800/20、腕 200/1；备份原文件）=="
    CFG="$DEST/sdk_1120_rc/1120_rc/sdk/config"
    [ -d "$CFG" ] || { echo "!! PC2 上没有 $CFG（SDK 未安装？）"; exit 2; }
    TS=$(date +%Y%m%d_%H%M%S)
    if [ -f "$CFG/atomW_controlParams.json" ]; then
        cp -a "$CFG/atomW_controlParams.json" "$CFG/atomW_controlParams.json.bak_$TS"
        echo "   原文件备份为 atomW_controlParams.json.bak_$TS"
    fi
    cp "$ROOT/config/atomW_controlParams.json" "$CFG/atomW_controlParams.json.new" \
        && mv "$CFG/atomW_controlParams.json.new" "$CFG/atomW_controlParams.json"
    echo "   已安装：$(md5sum "$CFG/atomW_controlParams.json")"
    echo "   （保持器下次启动时读取；运行中的保持器要先 LB+A 回阻尼再重启才生效）"
fi

cat <<'EOT'

安装完成。部署本身没有让机器人动。
下一步（现场，全部由人操作）：
  1) 手柄 LB+A 回阻尼态；托住头；robot_ctl.py status 确认 lift 0/3 LOCKED、零报码
  2) robot_ctl.py enable --confirm（仅上肢 17 轴）
  3) ctrl_hold.py start（FSM=1 下起 100 Hz 推流，目标=实测，不动）
  4) 手柄 LT+RT 进调试态；ctrl_hold.py status 确认 FSM=2 / HOLD / rate>=90Hz
  5) task_run.py --hand-check [--arm left]
  6) 现场规划 -> plan_review -> dry-run -> --go --stop-after insert
详见 README.md 与 docs/。
EOT
