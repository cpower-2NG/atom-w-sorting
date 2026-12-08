#!/usr/bin/env bash
# 安装拆分刚度到 PC2 的 SDK 配置（肩/肘 800/20，腕 200/1），自动备份原文件。
# 不改下肢/腰/头；不会重启保持器。
# 用法：bash scripts/apply_arm_gains.sh [ssh别名]
set -euo pipefail
HOST=${1:-dobot-pc2}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
SRC="$ROOT/config/atomW_controlParams.json"
DST_REL='sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json'

[ -f "$SRC" ] || { echo "缺少 $SRC"; exit 2; }
ssh -o BatchMode=yes "$HOST" "test -d ~/sdk_1120_rc/1120_rc/sdk/config" || {
    echo "PC2 上没有 ~/sdk_1120_rc/1120_rc/sdk/config"; exit 2; }

TS=$(date +%Y%m%d_%H%M%S)
echo "== 备份原增益 =="
ssh "$HOST" "cd ~/sdk_1120_rc/1120_rc/sdk/config && cp -a atomW_controlParams.json atomW_controlParams.json.bak_${TS} && ls -l atomW_controlParams.json.bak_${TS}"

echo "== 上传拆分增益 =="
scp -q "$SRC" "$HOST:~/sdk_1120_rc/1120_rc/sdk/config/atomW_controlParams.json.new"
ssh "$HOST" "cd ~/sdk_1120_rc/1120_rc/sdk/config && mv atomW_controlParams.json.new atomW_controlParams.json && md5sum atomW_controlParams.json"

echo "== 核对关键项（应看到 800/20、200/1）=="
ssh "$HOST" "cd ~/sdk_1120_rc/1120_rc/sdk/config && python3 - <<'PY'
import json
d=json.load(open('atomW_controlParams.json'))
for i in (13,16,17,20,23,24,18,19,25,26):
    print(i, d[i].get('name'), d[i].get('kp'), d[i].get('kd'))
PY"

cat <<'EOT'

安装完成。
生效方式：保持器启动时读取该文件。
  FSM=2 下不能直接重启：先手柄 LB+A 回阻尼 -> 起新保持器 -> LT+RT 进调试。
  若只是下一次开机使用，则无需操作。
撤销：bash scripts/restore_arm_gains.sh
EOT
