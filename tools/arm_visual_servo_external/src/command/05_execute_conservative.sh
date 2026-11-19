#!/bin/bash
# 真机运动 - 保守参数（步长4、偏移80、低增益）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 真机运动（保守参数） ==="
echo "参数: max_step=4, max_excursion=80, gain=0.5, damping=0.15, duration=0.5, settle=0.3"
echo "木块已挪开？按回车开始运动..."
read
python3 "$H" start --execute --yes \
  --param max_step=4 \
  --param max_excursion=80 \
  --param max_cycles=40 \
  --param gain=0.5 \
  --param damping=0.15 \
  --param duration_s=0.5 \
  --param settle_s=0.3
python3 "$H" watch --interval 0.5 --timeout 60
echo "=== 日志: $LOG ==="
