#!/usr/bin/env bash
# 只读保存 RGB/depth camera_info 完整输出。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"; cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD); print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}"; TARGET="${C[1]}"
REMOTE='''export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
echo __RGB_BEGIN__
timeout 15 ros2 topic echo /depth_cam/rgb/camera_info --once
echo __RGB_END__
echo __DEPTH_BEGIN__
timeout 15 ros2 topic echo /depth_cam/depth/camera_info --once
echo __DEPTH_END__
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")" | tee "$SCRIPT_DIR/query_camera_info_full.log"
