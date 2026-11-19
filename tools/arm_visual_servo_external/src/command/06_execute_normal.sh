#!/bin/bash
# 真机运动 - 标准参数（步长8、偏移100）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 真机运动（标准参数） ==="
echo "参数: max_step=8, max_excursion=100"
echo "木块已挪开？按回车开始运动..."
read
python3 "$H" start --execute --yes \
  --param max_step=8 \
  --param max_excursion=100 \
  --param max_cycles=40
python3 "$H" watch --interval 0.5 --timeout 60
echo "=== 日志: $LOG ==="
