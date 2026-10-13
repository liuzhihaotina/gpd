#!/usr/bin/env bash
# 开发机入口：把当前本地抓取脚本放入机械臂容器临时运行树。
# 容器内部使用 zsh；dry-run；不移动机械臂。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

readarray -t CONFIG < <(python3 - <<'PY'
import shlex
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(shlex.quote(ARM_SSH_PASSWORD))
print(shlex.quote(ROBOT_SSH_TARGET))
PY
)
PASSWORD="${CONFIG[0]}"
TARGET="${CONFIG[1]}"

b64() { base64 -w0 "$1"; }
REAL_GRASP_PAYLOAD=$(b64 /ws/scripts/real_grasp.zsh)
RUN_GRASP_PAYLOAD=$(b64 /ws/aurora930_ros2_pcd_bridge/run_grasp.sh)
SEGMENT_PAYLOAD=$(b64 /ws/aurora930_ros2_pcd_bridge/segment_object.py)
VIS_PAYLOAD=$(b64 /ws/aurora930_ros2_pcd_bridge/visualize_grasps.py)
POSE_PAYLOAD=$(b64 /ws/aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py)

REMOTE_CMD=$(cat <<EOF
set -e
set -o pipefail
R=/tmp/gpd-runtime
rm -rf "\$R"
mkdir -p "\$R/scripts" "\$R/aurora930_ros2_pcd_bridge"
ln -s /home/ubuntu/gpd/cfg "\$R/cfg"
ln -s /home/ubuntu/gpd/models "\$R/models"
ln -s /home/ubuntu/gpd/build "\$R/build"
ln -s /home/ubuntu/gpd/deptrum_ws "\$R/deptrum_ws"
ln -s /home/ubuntu/gpd/aurora930_ros2_pcd_bridge/pcd "\$R/aurora930_ros2_pcd_bridge/pcd"
printf %s '$REAL_GRASP_PAYLOAD' | base64 -d > "\$R/scripts/real_grasp.zsh"
printf %s '$RUN_GRASP_PAYLOAD' | base64 -d > "\$R/aurora930_ros2_pcd_bridge/run_grasp.sh"
printf %s '$SEGMENT_PAYLOAD' | base64 -d > "\$R/aurora930_ros2_pcd_bridge/segment_object.py"
printf %s '$VIS_PAYLOAD' | base64 -d > "\$R/aurora930_ros2_pcd_bridge/visualize_grasps.py"
printf %s '$POSE_PAYLOAD' | base64 -d > "\$R/aurora930_ros2_pcd_bridge/gpd_pose_to_arm.py"
chmod +x "\$R/scripts/real_grasp.zsh" "\$R/aurora930_ros2_pcd_bridge/run_grasp.sh"
export REPO="\$R"
export ROS_DOMAIN_ID=100
export need_compile=False
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
cd "\$R"
./scripts/real_grasp.zsh --relaxed --auto-workspace --object-height 0.028 --dry-run --no-pull
EOF
)

echo "连接 $TARGET / ArmPiUltra"
echo "临时运行树=/tmp/gpd-runtime；容器 shell=zsh；dry-run；不移动机械臂。"
set +e
SSHPASS="$PASSWORD" sshpass -e ssh \
  -o StrictHostKeyChecking=no \
  -o ConnectTimeout=10 \
  "$TARGET" \
  "docker exec -i -u ubuntu -w /home/ubuntu/gpd ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE_CMD")"
RC=$?
set -e
echo "远端退出码：$RC"
exit "$RC"
