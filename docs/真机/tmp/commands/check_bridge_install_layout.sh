#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
import shlex
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(shlex.quote(ARM_SSH_PASSWORD)); print(shlex.quote(ROBOT_SSH_TARGET))
PY
)
PASSWORD="${C[0]}"; TARGET="${C[1]}"
REMOTE='''set +e
for p in /home/ubuntu/gpd/deptrum_ws/install /home/ubuntu/gpd/deptrum_ws/install/aurora930_ros2_pcd_bridge /home/ubuntu/gpd/deptrum_ws/install/aurora930_ros2_pcd_bridge/share/aurora930_ros2_pcd_bridge; do
  echo "--- $p"
  ls -la "$p" 2>/dev/null | head -40
done
find /home/ubuntu/gpd/deptrum_ws/install/aurora930_ros2_pcd_bridge -maxdepth 4 -type f -o -type l 2>/dev/null | sort | head -100
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")"
