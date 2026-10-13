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
printenv | grep -E "^(ROS|AMENT|COLCON|PYTHONPATH)" || true
for p in /home/ubuntu/gpd/deptrum_ws/install /home/ubuntu/gpd/aurora930_ros2_pcd_bridge /home/ubuntu/ros2_ws/install; do
  echo "--- $p"
  find "$p" -maxdepth 5 \( -name package.xml -o -name local_setup.zsh -o -name aurora930_pc2_to_pcd_node -o -name 'aurora930_ros2_pcd_bridgeConfig.cmake' \) -print 2>/dev/null | head -80
done
ros2 pkg prefix aurora930_ros2_pcd_bridge 2>&1 || true
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")"
