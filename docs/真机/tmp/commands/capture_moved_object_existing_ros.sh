#!/usr/bin/env bash
# 开发机入口：使用机械臂上已手动启动的 ROS/相机驱动。
# 不停止/重启 ROS，不控制机械臂；采集移动后木块并离线跑 GPD。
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

REMOTE_SCRIPT='/tmp/capture_moved_object_existing_ros.zsh'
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
if [[ -f /home/ubuntu/gpd/deptrum_ws/install/local_setup.zsh ]]; then
  source /home/ubuntu/gpd/deptrum_ws/install/local_setup.zsh
fi
REPO=/home/ubuntu/gpd
BRIDGE=$REPO/aurora930_ros2_pcd_bridge
PCD_DIR=$BRIDGE/pcd
mkdir -p "$PCD_DIR"
print "等待现有点云话题，最多90秒"
start=$SECONDS
until timeout 5 ros2 topic echo /depth_cam/depth_registered/points --once >/dev/null 2>&1; do
  (( SECONDS - start >= 90 )) && { print -u2 "点云话题90秒内无数据"; exit 2; }
  sleep 2
 done
print "采集移动后木块点云"
capture_start=$(date +%s)
set +e
timeout 60 ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py \
  topic_name:=/depth_cam/depth_registered/points \
  image_topic:=/depth_cam/rgb/image_raw \
  output_dir:="$PCD_DIR" \
  save_every_frame:=false
capture_rc=$?
set -e
(( capture_rc == 0 || capture_rc == 124 )) || exit "$capture_rc"
PCD=$(find "$PCD_DIR" -maxdepth 1 -type f -name '*.pcd' ! -name '*_raw.pcd' \
  -newermt "@$capture_start" -printf '%T@ %p\n' 2>/dev/null | sort -nr | sed -n '1p' | cut -d' ' -f2-)
[[ -n "$PCD" && -f "$PCD" ]] || { print -u2 "未找到新PCD"; exit 3; }
print "新PCD=$PCD"
cd "$REPO"
./aurora930_ros2_pcd_bridge/run_grasp.sh \
  --pcd "$PCD" \
  --relaxed \
  --auto-workspace \
  --object-height 0.028 \
  --num 1
print "完成：未发送任何机械臂命令"
ZSH
)
PAYLOAD=$(printf '%s' "$REMOTE_CONTENT" | base64 -w0)
REMOTE_CMD="set -o pipefail; printf %s '$PAYLOAD' | base64 -d > '$REMOTE_SCRIPT' && chmod +x '$REMOTE_SCRIPT' && '$REMOTE_SCRIPT'"

echo "连接 $TARGET / ArmPiUltra"
echo "使用现有 ROS/驱动；容器 zsh；等待点云最多90秒；不移动机械臂。"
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
