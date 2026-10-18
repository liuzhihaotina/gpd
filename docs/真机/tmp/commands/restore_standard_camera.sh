#!/usr/bin/env bash
# 恢复标准相机驱动；不重启机械臂SDK，不发舵机命令。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD)
print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}"
TARGET="${C[1]}"
REMOTE=$(cat <<'ZSH'
set -e
export ROS_DOMAIN_ID=100
export need_compile=False
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
source /opt/ros/humble/setup.zsh
source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
camera_pid=$(ps -eo pid=,args= | awk '$0 ~ /\/opt\/ros\/humble\/bin\/ros2 launch peripherals depth_camera.launch.py$/ {print $1; exit}')
if [[ -n "$camera_pid" ]]; then
  print "相机launch已存在 pid=$camera_pid"
else
  : >| /tmp/restored_camera.log
  setsid ros2 launch peripherals depth_camera.launch.py >| /tmp/restored_camera.log 2>&1 &
  pid=$!
  print "已启动标准相机launch pid=$pid"
fi
start=$SECONDS
until timeout 5 ros2 topic echo /depth_cam/depth/image_raw --once >/dev/null 2>&1; do
  if (( SECONDS-start >= 90 )); then
    [[ -f /tmp/restored_camera.log ]] && tail -100 /tmp/restored_camera.log >&2
    exit 2
  fi
  sleep 2
done
print "深度话题已恢复"
# DDS discovery can lag behind first image reception. Parameter inspection is
# diagnostic only and must not hang or misreport a successful camera restore.
if ! timeout 10 ros2 param get /aurora/aurora threshold_size; then
  print -u2 "警告：Aurora参数查询未就绪/超时；请另核对节点与参数，深度流已恢复。"
fi
print "机械臂SDK进程："
ps -eo pid,pgid,args | grep "ros2 launch sdk armpi_ultra.launch.py" | grep -v grep || true
ZSH
)
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")"
