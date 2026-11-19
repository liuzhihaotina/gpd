#!/bin/bash
# 清理节点缓存并重启（代码更新后如果仍然有问题时执行）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 清理缓存并重启节点 ==="

echo "1. 停止旧节点..."
sshpass -e ssh pi@192.168.43.185 \
  "docker exec ArmPiUltra pkill -f resident_servo_node" || true
sleep 2

echo "2. 清理 Python 缓存..."
sshpass -e ssh pi@192.168.43.185 \
  "docker exec -u ubuntu ArmPiUltra rm -rf /tmp/resident_servo/__pycache__"

echo "3. 启动新节点..."
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py
python3 "$H" launch

echo "=== 日志: $LOG ==="
