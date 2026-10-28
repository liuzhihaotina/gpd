#!/bin/bash
# 恢复舵机硬件读取
#
# 触发症状（2026-10-28 实测）：
#   servo_delta_move 返回 status=REFUSED reason=bus_silent_all_axes
#   （detail=missing:1,2,3,4,5,6），heartbeat 正常，battery 约 7.6 V，
#   /controller_manager/servo_states 的 stamp 在走但 position 冻结、voltage=0。
#
# 已排除：串口被多进程占用（lsof 只有 ros_robot_controller）、USB 重枚举（dmesg 无事件）、
#         节点崩溃（日志干净）、电池欠压（7626 mV 稳定）。
# 定位：舵机总线整体不应答 —— 服务端返回 success=True 但六个舵机 state 全空。
#       重启 ros_robot_controller 能短暂恢复（约 2 次读取），随后再次静默。
#
# 结论：这是**舵机供电/总线硬件侧**问题，软件只能降温+重拉。
#       根因解决需要物理断电重开舵机电源（电池开关），本脚本会明确提示这一步。
#
# 用法：
#   bash 12_hw_recover.sh            # 只重拉 ROS 栈并验证
#   bash 12_hw_recover.sh --park     # 读通后顺带回 home
set -u
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/recover_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) 硬件恢复 ==="

PARK=0
[ "${1:-}" = "--park" ] && PARK=1
HD=/ws/tools/arm_visual_servo_external/src/human_direct

export ARM_SSH_PASSWORD=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ARM_SSH_PASSWORD)")
TARGET=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ROBOT_SSH_TARGET)")

echo "--- 1. 停常驻节点（释放 /tmp/servo_delta_move.lock） ---"
python3 "$HD/resident_servo_ctl.py" quit 2>/dev/null | tail -2

echo "--- 2. 停 sdk 栈（保留 depth_camera） ---"
# 用 [x] 技巧避免 pkill 匹配到本脚本自身的命令行
sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
  "docker exec -u ubuntu ArmPiUltra /bin/bash -lc '
     pkill -TERM -f \"[r]os2 launch sdk\"; sleep 2
     for p in \$(pgrep -f \"[r]os_robot_controller|[s]ervo_controller|[k]inematics\"); do kill -TERM \$p 2>/dev/null; done
     sleep 3; pgrep -af \"[r]os_robot_controller\" | head -2; echo stopped'"

echo "--- 3. 重拉 sdk 栈（必须带 need_compile=False / CAMERA_TYPE / CHASSIS_TYPE，否则 KeyError: need_compile） ---"
sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
  "docker exec -d -u ubuntu -w /home/ubuntu ArmPiUltra /bin/bash -lc \
     'export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None; \
      source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; \
      exec ros2 launch sdk armpi_ultra.launch.py > /tmp/armpi_recover.log 2>&1'"
sleep 18
sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
  "docker exec -u ubuntu ArmPiUltra /bin/bash -lc 'pgrep -af \"[r]os_robot_controller\" | head -2; tail -2 /tmp/armpi_recover.log'"

echo "--- 4. 只读验证（连测 3 次，看是否稳定） ---"
READ_OK=1
for i in 1 2 3; do
  python3 - "$HD" <<'PY'
import json, subprocess, sys
hd = sys.argv[1]
p = subprocess.run([sys.executable, f'{hd}/servo_delta_move.py',
                    '--deltas=0,0,0,0,0,0', '--source', 'hw', '--tolerance', '2', '--yes'],
                   capture_output=True, text=True, timeout=180)
i = p.stdout.find('{')
if i < 0:
    print('NO_JSON', p.stdout[-200:]); raise SystemExit(1)
d = json.loads(p.stdout[i:])
print('  status', d.get('status'), 'reason', d.get('reason'), 'detail', d.get('detail'))
raise SystemExit(0 if d.get('status') != 'REFUSED' else 1)
PY
  [ $? -eq 0 ] && READ_OK=0 || READ_OK=1
  sleep 3
done

if [ "$READ_OK" -eq 0 ] && [ "$PARK" -eq 1 ]; then
  echo "--- 5. 回 home ---"
  python3 /ws/tools/pure_vision_grasp/scripts/tool_pixel_calib.py park | tail -2
elif [ "$READ_OK" -eq 0 ]; then
  echo "读取正常（未要求回 home；需要时加 --park）"
else
  echo
  echo "读取仍失败（bus_silent_all_axes）。软件侧已排除端口占用/USB 重枚举/节点崩溃。"
  echo "下一步必须物理处理："
  echo "  1) 关闭机械臂电池开关，等 10 s，再打开（重置舵机总线与过流/过温保护）"
  echo "  2) 确认电池电压：ros2 topic echo --once /ros_robot_controller/battery（低于约 7.0 V 先充电）"
  echo "  3) 复测：bash 12_hw_recover.sh"
  echo "硬件复位后再跑本脚本即可；本脚本不会在读取失败时发任何运动。"
fi

echo "=== 日志: $LOG ==="
