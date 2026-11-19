#!/bin/bash
# 干跑测试（不动臂）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 干跑测试 ==="
echo "请手动挪开木块 1-2cm，然后按回车继续..."
read
python3 "$H" start
python3 "$H" watch --timeout 30
echo "=== 日志: $LOG ==="
