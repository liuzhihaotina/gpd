#!/usr/bin/env bash
# 临时验证：在机械臂容器内测试硬件读取是否正常
set -euo pipefail

export ROBOT_HOST=192.168.43.185
export ROBOT_USER=pi
export ARM_SSH_PASSWORD="raspberry"

echo "=== 连接机械臂容器 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh -o ConnectTimeout=8 "$ROBOT_USER@$ROBOT_HOST" \
  "docker exec -i -u ubuntu ArmPiUltra zsh -c '
    cd /ws/tools/arm_visual_servo_external &&
    echo \"=== 容器内 Python 环境 ===\" &&
    python3 -c \"from servo_controller_msgs.msg import ServoStateList; print(\\\"servo_controller_msgs OK\\\")\" &&
    echo \"=== 测试硬件只读 ===\" &&
    python3 src/human_direct/servo_delta_move.py --deltas=0,0,0,0,0,0 --source hw --tolerance 2 --yes
  '"
