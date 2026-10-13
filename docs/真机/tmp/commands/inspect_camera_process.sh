#!/usr/bin/env bash
# 只读：识别相机驱动和机械臂SDK进程，不发送动作。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"; cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD); print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}"; TARGET="${C[1]}"
REMOTE='''echo "=== ROS nodes ==="
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
export ROS_DOMAIN_ID=100
ros2 node list
echo "=== camera params ==="
ros2 param get /aurora/aurora threshold_size || true
ros2 param get /aurora/aurora align_mode || true
ros2 param get /aurora/aurora depth_correction || true
echo "=== processes ==="
ps -eo pid,ppid,pgid,lstart,args | grep -E "aurora930_node|depth_camera.launch|armpi_ultra.launch|ros2 launch peripherals|component_container" | grep -v grep || true
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")"
