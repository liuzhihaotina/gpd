#!/usr/bin/env bash
# 只读查询深度/RGB内参和点云frame_id。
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
REMOTE='''export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
echo "=== topics ==="
ros2 topic list | grep -E "depth_cam/.+(camera_info|points|image_raw)|depth_registered" || true
echo "=== pointcloud one ==="
timeout 12 ros2 topic echo /depth_cam/depth_registered/points --once --field header || true
for t in /depth_cam/rgb/camera_info /depth_cam/camera_info /depth_cam/ir/camera_info /depth_cam/depth/camera_info; do
  if ros2 topic list | grep -Fxq "$t"; then
    echo "=== $t ==="
    timeout 12 ros2 topic echo "$t" --once | grep -E "^(height|width|distortion_model|k:|p:|  - )" | head -40
  fi
done
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")"
