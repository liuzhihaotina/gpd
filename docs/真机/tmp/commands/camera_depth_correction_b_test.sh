#!/usr/bin/env bash
# depth_correction A/B中的B测试：临时false，结束后恢复标准true。
# 只重启相机进程；不碰机械臂SDK，不发布舵机命令。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"; cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD); print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}"; TARGET="${C[1]}"
SAMPLER64=$(base64 -w0 "$SCRIPT_DIR/sample_red_depth_projection.py")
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
printf %s '$SAMPLER64' | base64 -d > /tmp/sample_red_depth_projection.py
CAMERA_PID=''; RESTORED=0
stop_camera() {
  if [[ -n "\$CAMERA_PID" ]]; then
    kill -TERM -- "-\$CAMERA_PID" 2>/dev/null || true; sleep 3
    kill -KILL -- "-\$CAMERA_PID" 2>/dev/null || true
    wait "\$CAMERA_PID" 2>/dev/null || true; CAMERA_PID=''
  fi
}
wait_camera() {
  local expected="\$1" start=\$SECONDS
  until timeout 5 ros2 topic echo /depth_cam/depth/image_raw --once >/dev/null 2>&1; do
    if (( SECONDS-start >= 90 )); then
      [[ -f /tmp/camera_depth_correction_test.log ]] && tail -100 /tmp/camera_depth_correction_test.log >&2
      return 1
    fi
    sleep 2
  done
  local actual=\$(ros2 param get /aurora/aurora depth_correction | awk '{print \$NF}')
  print "depth_correction expected=\$expected actual=\$actual"
  [[ "\$actual" == "\$expected" ]]
}
start_standard() {
  : >| /tmp/camera_depth_correction_restore.log
  setsid ros2 launch peripherals depth_camera.launch.py >| /tmp/camera_depth_correction_restore.log 2>&1 &
  CAMERA_PID=\$!; wait_camera True; RESTORED=1
  local threshold=\$(ros2 param get /aurora/aurora threshold_size | awk '{print \$NF}')
  [[ "\$threshold" == 110 ]] || { print -u2 "恢复后threshold错误：\$threshold"; return 1; }
  local align=\$(ros2 param get /aurora/aurora align_mode | awk '{print \$NF}')
  [[ "\$align" == True ]] || { print -u2 "恢复后align错误：\$align"; return 1; }
  print "标准相机已恢复：depth_correction=True align=True threshold=110 pid=\$CAMERA_PID"
}
on_exit() {
  local rc=\$?
  if (( RESTORED == 0 )); then
    print "退出保护：恢复标准相机"
    stop_camera; start_standard || true
  fi
  return \$rc
}
trap on_exit EXIT INT TERM
sdk_pgid=\$(ps -eo pgid=,args= | awk '/ros2 launch sdk armpi_ultra.launch.py/ && !/awk/ {print \$1; exit}')
camera_pgid=\$(ps -eo pgid=,args= | awk '/\/opt\/ros\/humble\/bin\/ros2 launch peripherals depth_camera.launch.py$/ {print \$1; exit}')
[[ -n "\$camera_pgid" && -n "\$sdk_pgid" && "\$camera_pgid" != "\$sdk_pgid" ]] || exit 11
print "相机PGID=\$camera_pgid；机械臂SDK PGID=\$sdk_pgid（不触碰）"
[[ "\$(ros2 param get /aurora/aurora depth_correction | awk '{print \$NF}')" == True ]] || exit 12
[[ "\$(ros2 param get /aurora/aurora threshold_size | awk '{print \$NF}')" == 110 ]] || exit 13
cp /home/ubuntu/ros2_ws/src/peripherals/launch/include/aurora930.launch.py /tmp/aurora930_depth_correction_false.launch.py
sed -i "s/LaunchConfiguration('depth_correction', default=True)/LaunchConfiguration('depth_correction', default=False)/" /tmp/aurora930_depth_correction_false.launch.py
grep -q "depth_correction', default=False" /tmp/aurora930_depth_correction_false.launch.py || exit 14
ros2 launch /tmp/aurora930_depth_correction_false.launch.py --show-args >/tmp/depth_correction_false_show_args.txt
kill -TERM -- "-\$camera_pgid" 2>/dev/null || true; sleep 4
kill -KILL -- "-\$camera_pgid" 2>/dev/null || true; sleep 2
print '=== B: depth_correction=false ==='
: >| /tmp/camera_depth_correction_test.log
setsid ros2 launch /tmp/aurora930_depth_correction_false.launch.py >| /tmp/camera_depth_correction_test.log 2>&1 &
CAMERA_PID=\$!; wait_camera False
python3 /tmp/sample_red_depth_projection.py --label depth_correction_false --frames 12 | tee /tmp/depth_correction_false.jsonl
print '=== restore depth_correction=true threshold=110 ==='
stop_camera; start_standard
python3 /tmp/sample_red_depth_projection.py --label depth_correction_true_restored --frames 6 | tee /tmp/depth_correction_true_restored.jsonl
print '完成：标准相机已恢复；机械臂SDK未重启；未发舵机命令。'
trap - EXIT INT TERM
disown "\$CAMERA_PID" 2>/dev/null || true
EOF
)
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")" | tee "$SCRIPT_DIR/camera_depth_correction_b_test.log"
