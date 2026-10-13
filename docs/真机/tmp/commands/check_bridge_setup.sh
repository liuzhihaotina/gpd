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
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
source /home/ubuntu/gpd/deptrum_ws/install/aurora930_ros2_pcd_bridge/local_setup.zsh
export ROS_DOMAIN_ID=100
printf "pkg="; ros2 pkg prefix aurora930_ros2_pcd_bridge 2>&1
printf "launch="; ros2 pkg prefix aurora930_ros2_pcd_bridge 2>&1
printf "exec="; ros2 pkg executables aurora930_ros2_pcd_bridge 2>&1
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")"
