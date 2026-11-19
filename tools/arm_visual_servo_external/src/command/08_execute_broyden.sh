#!/bin/bash
# 真机运动 - 开启 Broyden 在线学习
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/resident_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 真机运动（Broyden 在线学习） ==="
echo "参数: broyden=true, max_step=4, max_excursion=100, gain=0.6, damping=0.1, duration=1.5"
echo "木块已挪开？按回车开始运动..."
read
python3 "$H" start --execute --yes \
  --param broyden=true \
  --param max_step=4 \
  --param max_excursion=100 \
  --param max_cycles=40 \
  --param gain=0.6 \
  --param damping=0.1 \
  --param duration_s=1.5 \
  --param settle_s=0.5 \
  --param hw_arrival_timeout=4.0
python3 "$H" watch --interval 0.5 --timeout 60
echo "=== 日志: $LOG ==="
