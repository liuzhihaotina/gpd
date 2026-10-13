#!/usr/bin/env bash
# 只读查询 depth_camera_link -> rgb_camera_link TF。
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
echo "=== depth -> rgb ==="
timeout 15 ros2 run tf2_ros tf2_echo depth_camera_link rgb_camera_link 2>&1 || true
echo "=== rgb -> depth ==="
timeout 15 ros2 run tf2_ros tf2_echo rgb_camera_link depth_camera_link 2>&1 || true
echo "=== tf_static count/sample ==="
timeout 12 ros2 topic echo /tf_static --once 2>&1 | head -240 || true
'''
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")" | tee "$SCRIPT_DIR/query_depth_rgb_tf.log"
