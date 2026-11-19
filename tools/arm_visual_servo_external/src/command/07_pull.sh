#!/bin/bash
# 拉取运行证据
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 拉取证据 ==="
python3 "$H" pull
echo "=== 日志: $LOG ==="
