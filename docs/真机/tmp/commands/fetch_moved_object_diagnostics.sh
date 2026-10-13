#!/usr/bin/env bash
# 下载机械臂最新 bridge/pcd PCD、raw PCD、RGB，并生成检查图。
# 不启动 ROS，不控制机械臂。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
readarray -t CONFIG < <(python3 - <<'PY'
import shlex
from command_config import ARM_SSH_PASSWORD, ROBOT_HOST, ROBOT_USER
print(shlex.quote(ARM_SSH_PASSWORD))
print(shlex.quote(ROBOT_HOST))
print(shlex.quote(ROBOT_USER))
PY
)
export SSH_PASSWORD="${CONFIG[0]}"
export ROBOT_HOST="${CONFIG[1]}"
export ROBOT_USER="${CONFIG[2]}"
export REMOTE_ROOT="/home/ubuntu/gpd/aurora930_ros2_pcd_bridge/pcd"
export LOCAL_DATA="/ws/docs/真机/tmp/data"
export LOCAL_CHECK="/ws/docs/真机/tmp/check_imgs"

exec bash "$SCRIPT_DIR/../scripts/fetch_latest_diagnostics.sh"
