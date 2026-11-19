#!/bin/bash
# 示教目标位姿（先手动把夹爪摆到理想的抓取前位置）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 示教目标 ==="
echo "启动节点..."
python3 "$H" launch
sleep 1
echo "示教..."
python3 "$H" teach
echo "=== 日志: $LOG ==="
