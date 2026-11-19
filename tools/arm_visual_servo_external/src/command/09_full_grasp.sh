#!/bin/bash
# 完整抓取流程：视觉伺服 → 下降 → 闭爪 → 抬升
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/grasp_$(date +%Y%m%d_%H%M%S).log"
H=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py
GRASP=/ws/tools/arm_visual_servo_external/src/human_direct/grasp_after_servo.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 完整抓取流程 ==="

echo "步骤 1: 视觉伺服靠近木块"
echo "木块已挪开？按回车开始靠近..."
read
python3 "$H" start --execute --yes \
  --param max_step=4 \
  --param max_excursion=80 \
  --param max_cycles=40 \
  --param gain=0.5 \
  --param damping=0.15 \
  --param duration_s=1.5 \
  --param settle_s=0.5 \
  --param hw_arrival_timeout=10.0

python3 "$H" watch --interval 0.5 --timeout 60

# 检查是否收敛
RESULT=$(python3 "$H" status | grep -o '"last_result":.*' | head -1)
if echo "$RESULT" | grep -q '"status": "CONVERGED"'; then
    echo "靠近成功，继续下降和抓取"
else
    echo "靠近失败或 HOLD，停止"
    exit 1
fi

echo ""
echo "步骤 2: 下降 → 闭爪 → 抬升"
echo "确认执行？按回车继续，Ctrl+C 取消..."
read
python3 "$GRASP" --descend 30 --grip 500 --lift 50 --duration 1.5

echo "=== 完成 ==="
echo "日志: $LOG"
