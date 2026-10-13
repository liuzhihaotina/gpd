#!/usr/bin/env bash
# 只测试 threshold_size=30，结束后无条件恢复标准110相机。
# 只重启相机；不碰机械臂SDK，不发布舵机命令。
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
SAMPLER64=$(base64 -w0 "$SCRIPT_DIR/sample_red_depth_validity.py")
REMOTE=$(cat <<EOF
set -e
set -o pipefail
export ROS_DOMAIN_ID=100
export need_compile=False
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
source /opt/ros/humble/setup.zsh
source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
printf %s '$SAMPLER64' | base64 -d > /tmp/sample_red_depth_validity.py
CAMERA_PID=''
RESTORED=0
stop_camera() {
  if [[ -n "\$CAMERA_PID" ]]; then
    kill -TERM -- "-\$CAMERA_PID" 2>/dev/null || true
    sleep 3
    kill -KILL -- "-\$CAMERA_PID" 2>/dev/null || true
    wait "\$CAMERA_PID" 2>/dev/null || true
    CAMERA_PID=''
  fi
}
wait_camera() {
  local expected="\$1" start=\$SECONDS
  until timeout 5 ros2 topic echo /depth_cam/depth/image_raw --once >/dev/null 2>&1; do
    if (( SECONDS-start >= 90 )); then
      [[ -f /tmp/camera_threshold_b.log ]] && tail -100 /tmp/camera_threshold_b.log >&2
      return 1
    fi
    sleep 2
  done
  local actual=\$(ros2 param get /aurora/aurora threshold_size | awk '{print \$NF}')
  print "threshold expected=\$expected actual=\$actual"
  [[ "\$actual" == "\$expected" ]]
}
start_standard() {
  : >| /tmp/camera_threshold_restore.log
  setsid ros2 launch peripherals depth_camera.launch.py >| /tmp/camera_threshold_restore.log 2>&1 &
  CAMERA_PID=\$!
  wait_camera 110
  RESTORED=1
  print "标准相机已恢复 pid=\$CAMERA_PID"
}
on_exit() {
  local rc=\$?
  if (( RESTORED == 0 )); then
    print "退出保护：恢复标准相机110"
    stop_camera
    start_standard || true
  fi
  return \$rc
}
trap on_exit EXIT INT TERM
# Verify arm SDK exists and get distinct process group.
sdk_pgid=\$(ps -eo pgid=,args= | awk '/ros2 launch sdk armpi_ultra.launch.py/ && !/awk/ {print \$1; exit}')
[[ -n "\$sdk_pgid" ]] || { print -u2 "机械臂SDK不存在"; exit 10; }
camera_pgid=\$(ps -eo pgid=,args= | awk '/\/opt\/ros\/humble\/bin\/ros2 launch peripherals depth_camera.launch.py$/ {print \$1; exit}')
[[ -n "\$camera_pgid" && "\$camera_pgid" != "\$sdk_pgid" ]] || { print -u2 "相机/SDK进程组检查失败"; exit 11; }
print "相机PGID=\$camera_pgid；机械臂SDK PGID=\$sdk_pgid（不触碰）"
actual=\$(ros2 param get /aurora/aurora threshold_size | awk '{print \$NF}')
[[ "\$actual" == 110 ]] || { print -u2 "起始threshold不是110：\$actual"; exit 12; }
# Prepare one-field modified temporary launch.
cp /home/ubuntu/ros2_ws/src/peripherals/launch/include/aurora930.launch.py /tmp/aurora930_threshold30.launch.py
sed -i "s/LaunchConfiguration('threshold_size', default=110)/LaunchConfiguration('threshold_size', default=30)/" /tmp/aurora930_threshold30.launch.py
grep -q "threshold_size', default=30" /tmp/aurora930_threshold30.launch.py || exit 13
ros2 launch /tmp/aurora930_threshold30.launch.py --show-args >/tmp/threshold30_show_args.txt
kill -TERM -- "-\$camera_pgid" 2>/dev/null || true
sleep 4
kill -KILL -- "-\$camera_pgid" 2>/dev/null || true
sleep 2
print '=== B: threshold_size=30 ==='
: >| /tmp/camera_threshold_b.log
setsid ros2 launch /tmp/aurora930_threshold30.launch.py >| /tmp/camera_threshold_b.log 2>&1 &
CAMERA_PID=\$!
wait_camera 30
python3 /tmp/sample_red_depth_validity.py --label threshold_30 --frames 8 | tee /tmp/threshold_30.jsonl
print '=== restore threshold_size=110 ==='
stop_camera
start_standard
python3 /tmp/sample_red_depth_validity.py --label threshold_110_restored --frames 4 | tee /tmp/threshold_110_restored.jsonl
print '完成：相机恢复110并保持运行；机械臂SDK未重启；未发舵机命令。'
trap - EXIT INT TERM
disown "\$CAMERA_PID" 2>/dev/null || true
EOF
)
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")" | tee "$SCRIPT_DIR/camera_threshold_b_test.log"
