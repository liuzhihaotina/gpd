#!/usr/bin/env bash
# 只读列出远端最新诊断文件；不下载、不控制机械臂。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD)
print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}"
TARGET="${C[1]}"
REMOTE_CMD='find /home/ubuntu/gpd/aurora930_ros2_pcd_bridge/pcd /home/ubuntu/gpd/diagnostic_pcd -maxdepth 2 -type f \( -name "*.pcd" -o -name "*.png" \) -printf "%T@ %p %s bytes\\n" 2>/dev/null | sort -nr | head -60'
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE_CMD")"
