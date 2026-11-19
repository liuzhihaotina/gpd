#!/bin/bash
# 停止常驻节点（摆臂前必须执行）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 停止节点 ==="
python3 "$H" quit
echo "节点已停止，现在可以手动摆臂"
echo "=== 日志: $LOG ==="
