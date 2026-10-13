#!/usr/bin/env bash
# 相机 threshold_size A/B 测试。
# 只重启相机进程组；不重启机械臂SDK，不发布 /servo_controller。
# 测试：当前110基线 -> 临时launch 30 -> 标准launch恢复110。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"; cd "$SCRIPT_DIR"
readarray -t C < <(python3 - <<'PY'
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
print(ARM_SSH_PASSWORD); print(ROBOT_SSH_TARGET)
PY
)
PASSWORD="${C[0]}"; TARGET="${C[1]}"
SAMPLER64=$(base64 -w0 "$SCRIPT_DIR/sample_red_depth_validity.py")
REMOTE=$(cat <<EOF
set -e
set -o pipefail
export ROS_DOMAIN_ID=100
export need_compile=False
export CAMERA_TYPE=aurora
export CHASSIS_TYPE=None
source /opt/ros/humble/setup.zsh
source /home/ubuntu/ros2_ws/install/setup.zsh
printf %s '$SAMPLER64' | base64 -d > /tmp/sample_red_depth_validity.py
CAMERA_LOG=/tmp/camera_threshold_ab.log
CAMERA_PID=''
cleanup_camera() {
  if [[ -n "\$CAMERA_PID" ]]; then
    kill -TERM -- "-\$CAMERA_PID" 2>/dev/null || true
    sleep 3
    kill -KILL -- "-\$CAMERA_PID" 2>/dev/null || true
    wait "\$CAMERA_PID" 2>/dev/null || true
    CAMERA_PID=''
  fi
}
wait_camera() {
  local requested="\$1" start=\$SECONDS
  until timeout 5 ros2 topic echo /depth_cam/depth/image_raw --once >/dev/null 2>&1; do
    if (( SECONDS - start >= 90 )); then
      print -u2 "相机 threshold=\$requested 90秒内无深度数据"
      tail -100 "\$CAMERA_LOG" >&2
      return 1
    fi
    sleep 2
  done
  local actual
  actual=\$(ros2 param get /aurora/aurora threshold_size | awk '{print \$NF}')
  print "camera threshold requested=\$requested actual=\$actual pid=\$CAMERA_PID"
  [[ "\$actual" == "\$requested" ]]
}
start_file_launch() {
  local file="\$1" requested="\$2"
  : >| "\$CAMERA_LOG"
  setsid ros2 launch "\$file" >| "\$CAMERA_LOG" 2>&1 &
  CAMERA_PID=\$!
  wait_camera "\$requested"
}
start_standard_launch() {
  : >| "\$CAMERA_LOG"
  setsid ros2 launch peripherals depth_camera.launch.py >| "\$CAMERA_LOG" 2>&1 &
  CAMERA_PID=\$!
  wait_camera 110
}
# Identify exactly one current camera launch PGID. Never target the ArmPi SDK launch.
pgids=(\${(f)\$(ps -eo pgid=,args= | awk '/ros2 launch peripherals depth_camera.launch.py/ && !/awk/ {print \$1}' | sort -u)})
(( \${#pgids[@]} == 1 )) || { print -u2 "期望1个相机进程组，实际=\${pgids[@]}"; exit 10; }
CAMERA_PGID=\$pgids[1]
SDK_PGID=\$(ps -eo pgid=,args= | awk '/ros2 launch sdk armpi_ultra.launch.py/ && !/awk/ {print \$1; exit}')
print "当前相机PGID=\$CAMERA_PGID；机械臂SDK PGID=\$SDK_PGID（不触碰）"
[[ -n "\$SDK_PGID" && "\$CAMERA_PGID" != "\$SDK_PGID" ]] || exit 11
actual=\$(ros2 param get /aurora/aurora threshold_size | awk '{print \$NF}')
[[ "\$actual" == 110 ]] || { print -u2 "当前threshold不是110：\$actual"; exit 12; }
print '=== A: current threshold=110 ==='
python3 /tmp/sample_red_depth_validity.py --label threshold_110 --frames 8 | tee /tmp/threshold_110.jsonl
# Prepare temporary launch before stopping camera. Change only threshold_size default.
cp /home/ubuntu/ros2_ws/src/peripherals/launch/include/aurora930.launch.py /tmp/aurora930_threshold30.launch.py
sed -i "s/LaunchConfiguration('threshold_size', default=110)/LaunchConfiguration('threshold_size', default=30)/" /tmp/aurora930_threshold30.launch.py
grep -q "threshold_size', default=30" /tmp/aurora930_threshold30.launch.py || { print -u2 '临时launch替换失败'; exit 13; }
# Verify ROS accepts path-style launch before stopping existing camera.
ros2 launch /tmp/aurora930_threshold30.launch.py --show-args >/tmp/threshold30_show_args.txt
kill -TERM -- "-\$CAMERA_PGID" 2>/dev/null || true
sleep 4
kill -KILL -- "-\$CAMERA_PGID" 2>/dev/null || true
sleep 2
trap 'cleanup_camera' EXIT INT TERM
print '=== B: temporary threshold=30 ==='
start_file_launch /tmp/aurora930_threshold30.launch.py 30
python3 /tmp/sample_red_depth_validity.py --label threshold_30 --frames 8 | tee /tmp/threshold_30.jsonl
cleanup_camera
print '=== restore standard threshold=110 ==='
start_standard_launch
python3 /tmp/sample_red_depth_validity.py --label threshold_110_restored --frames 4 | tee /tmp/threshold_110_restored.jsonl
print '恢复完成：相机标准launch保持运行；机械臂SDK未重启；未发舵机命令。'
trap - EXIT INT TERM
disown "\$CAMERA_PID" 2>/dev/null || true
EOF
)
SSHPASS="$PASSWORD" sshpass -e ssh -T -o StrictHostKeyChecking=no -o ConnectTimeout=10 "$TARGET" \
  "docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc $(printf '%q' "$REMOTE")" | tee "$SCRIPT_DIR/camera_threshold_ab_test.log"
