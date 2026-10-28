#!/bin/bash
# 恢复舵机硬件读取（hardware_read_failed 时使用）
#
# 症状：driver heartbeat 正常、但 position 读取失败，servo_delta_move 返回
#       status=REFUSED reason=hardware_read_failed；所有动作被拒，机械臂保持原位。
# 做法：停常驻节点 → 停 ROS 栈 → 重新拉起厂商栈 → 只读验证 → 可选回 home。
#
# 只读验证失败时不会发任何运动指令。
set -u
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/recover_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) 硬件恢复 ==="

export ARM_SSH_PASSWORD=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ARM_SSH_PASSWORD)")
TARGET=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ROBOT_SSH_TARGET)")

run_in_container() {
  sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
    "docker exec -u ubuntu ArmPiUltra /bin/zsh -lc '$1'"
}

echo "--- 1. 停常驻节点（释放锁） ---"
python3 /ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py quit 2>/dev/null | tail -2

echo "--- 2. 停 ROS 栈 ---"
run_in_container 'source /opt/ros/humble/setup.zsh >/dev/null 2>&1; ~/.stop_ros.sh 2>/dev/null; sleep 3; pgrep -af ros_robot_controller | head -3'

echo "--- 3. 重新拉起厂商栈 ---"
run_in_container 'export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; nohup ros2 launch sdk armpi_ultra.launch.py > /tmp/armpi_relaunch.log 2>&1 & sleep 12; echo launched'

echo "--- 4. 只读验证 ---"
python3 - <<'PY'
import json, subprocess, sys
cmd = [sys.executable, '/ws/tools/arm_visual_servo_external/src/human_direct/servo_delta_move.py',
       '--deltas=0,0,0,0,0,0', '--source', 'hw', '--tolerance', '2', '--yes']
p = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
i = p.stdout.find('{')
if i < 0:
    print('NO_JSON', p.stdout[-300:]); raise SystemExit(2)
d = json.loads(p.stdout[i:])
print('status', d.get('status'), 'reason', d.get('reason'))
print('hardware', json.dumps(d.get('all_pulses') or d.get('current_pulse'), ensure_ascii=False))
raise SystemExit(0 if d.get('status') != 'REFUSED' else 3)
PY
READ_OK=$?
echo "read_result=$READ_OK"

if [ "$READ_OK" -eq 0 ]; then
  echo "--- 5. 回 home ---"
  python3 /ws/tools/pure_vision_grasp/scripts/tool_pixel_calib.py park | tail -2
else
  echo "读取仍失败：不发任何运动。检查 /tmp/armpi_relaunch.log 与 /dev/rrc 占用。"
fi

echo "=== 日志: $LOG ==="
