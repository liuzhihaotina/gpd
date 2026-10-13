#!/usr/bin/env bash
# 使用现有机械臂 ROS/驱动采集 raw + unfiltered PCD。
# 不停止/启动 ROS，不控制机械臂。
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
REMOTE_SCRIPT='/tmp/capture_raw_unfiltered_existing_ros.zsh'
REMOTE_CONTENT=$(cat <<'ZSH'
#!/usr/bin/env zsh
set -e
set -o pipefail
export ROS_DOMAIN_ID=100
export need_compile=False
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
export AMENT_PREFIX_PATH=/home/ubuntu/gpd/deptrum_ws/install:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=/home/ubuntu/gpd/deptrum_ws/install:$CMAKE_PREFIX_PATH
export PATH=/home/ubuntu/gpd/deptrum_ws/install/aurora930_ros2_pcd_bridge/lib/aurora930_ros2_pcd_bridge:$PATH
REPO=/home/ubuntu/gpd
PCD_DIR=$REPO/aurora930_ros2_pcd_bridge/pcd
print "等待现有点云话题，最多90秒"
start=$SECONDS
until timeout 5 ros2 topic echo /depth_cam/depth_registered/points --once >/dev/null 2>&1; do
  (( SECONDS - start >= 90 )) && { print -u2 "点云话题90秒内无数据"; exit 2; }
  sleep 2
done
capture_start=$(date +%s)
print "采集raw和unfiltered点云"
set +e
NODE=/home/ubuntu/gpd/deptrum_ws/install/aurora930_ros2_pcd_bridge/lib/aurora930_ros2_pcd_bridge/pc2_to_pcd_node
[[ -x "$NODE" ]] || { print -u2 "桥接节点不存在：$NODE"; exit 4; }
timeout 60 "$NODE" \
  --ros-args \
  -p topic_name:=/depth_cam/depth_registered/points \
  -p image_topic:=/depth_cam/rgb/image_raw \
  -p output_dir:="$PCD_DIR" \
  -p save_every_frame:=false \
  -p save_raw:=true \
  -p enable_filtering:=false
rc=$?
set -e
(( rc == 0 || rc == 124 )) || exit "$rc"
PCD=$(find "$PCD_DIR" -maxdepth 1 -type f -name '*.pcd' ! -name '*_raw.pcd' \
  -newermt "@$capture_start" -printf '%T@ %p\n' 2>/dev/null | sort -nr | sed -n '1p' | cut -d' ' -f2-)
[[ -n "$PCD" && -f "$PCD" ]] || { print -u2 "未找到新unfiltered PCD"; exit 3; }
print "新unfiltered PCD=$PCD"
RAW="${PCD%.pcd}_raw.pcd"
[[ -f "$RAW" ]] && print "新raw PCD=$RAW"
ZSH
)
PAYLOAD=$(printf '%s' "$REMOTE_CONTENT" | base64 -w0)
REMOTE_CMD="set -o pipefail; printf %s '$PAYLOAD' | base64 -d > '$REMOTE_SCRIPT' && chmod +x '$REMOTE_SCRIPT' && '$REMOTE_SCRIPT'"
echo "连接 $TARGET / ArmPiUltra"
echo "使用现有 ROS/驱动；raw+unfiltered；不移动机械臂。"
set +e
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu -w /home/ubuntu/gpd ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE_CMD")"
RC=$?
set -e
echo "远端退出码：$RC"
exit "$RC"
