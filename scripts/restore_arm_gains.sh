#!/usr/bin/env bash
# 恢复 PC2 的 SDK 增益：优先恢复最新的 .bak_*，否则装回厂商默认文件。
# 用法：bash scripts/restore_arm_gains.sh [ssh别名]
set -euo pipefail
HOST=${1:-dobot-pc2}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
VENDOR="$ROOT/config/atomW_controlParams.vendor.json"
CFG='~/sdk_1120_rc/1120_rc/sdk/config'

echo "== 现有备份 =="
ssh "$HOST" "ls -1t $CFG/atomW_controlParams.json.bak_* 2>/dev/null | head -5 || true"

LATEST=$(ssh "$HOST" "ls -1t $CFG/atomW_controlParams.json.bak_* 2>/dev/null | head -1 || true")
if [ -n "${LATEST:-}" ]; then
    echo "== 恢复最新备份：$LATEST =="
    ssh "$HOST" "cp -a '$LATEST' $CFG/atomW_controlParams.json && md5sum $CFG/atomW_controlParams.json"
else
    echo "== 没有备份，装回厂商默认 =="
    [ -f "$VENDOR" ] || { echo "缺少 $VENDOR"; exit 2; }
    scp -q "$VENDOR" "$HOST:$CFG/atomW_controlParams.json.new"
    ssh "$HOST" "cd $CFG && mv atomW_controlParams.json.new atomW_controlParams.json && md5sum atomW_controlParams.json"
fi

cat <<'EOT'

恢复完成。生效需重启保持器（先 LB+A 回阻尼）。
EOT
