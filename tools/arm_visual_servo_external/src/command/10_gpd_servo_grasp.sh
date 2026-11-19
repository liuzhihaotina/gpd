#!/bin/bash
# GPD + 视觉伺服完整自动化抓取
# 
# 流程：
#   1. 调用 GPD 脚本（需要修改为在预抓取位停止）
#   2. 视觉伺服示教（在预抓取位记录目标）
#   3. 执行视觉伺服精修
#   4. 下降 + 闭爪 + 抬升
#
# 当前版本：手动把臂移到预抓取位后，从步骤 2 开始

set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/gpd_servo_$(date +%Y%m%d_%H%M%S).log"
SERVO_CTL=/ws/tools/arm_visual_servo_external/src/human_direct/resident_servo_ctl.py
GRASP_AFTER=/ws/tools/arm_visual_servo_external/src/human_direct/grasp_after_servo.py

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === GPD + 视觉伺服完整抓取 ==="

echo ""
echo "步骤 0: 将臂移到预抓取位"
echo "（暂时跳过 GPD，请手动或用其他方式把臂移到木块上方 3-5cm）"
echo "确认臂已在预抓取位？按回车继续..."
read

# TODO: 待相机问题解决后，恢复 GPD 调用：
# export ROBOT_HOST=192.168.43.185
# bash /ws/scripts/real_grasp.sh --stop-at-pregrasp --yes
# if [ $? -ne 0 ]; then
#     echo "GPD 脚本失败，停止"
#     exit 1
# fi

echo ""
read

echo ""
echo "步骤 1: 视觉伺服示教"
python3 "$SERVO_CTL" launch
sleep 1
python3 "$SERVO_CTL" teach

echo ""
echo "步骤 2: 视觉伺服精修（从当前位置靠近目标）"
python3 "$SERVO_CTL" start --execute --yes \
  --param max_step=4 \
  --param max_excursion=60 \
  --param max_cycles=20 \
  --param gain=0.5 \
  --param damping=0.15 \
  --param duration_s=1.5 \
  --param settle_s=0.5 \
  --param hw_arrival_timeout=10.0

python3 "$SERVO_CTL" watch --interval 0.5 --timeout 40

# 检查是否收敛
RESULT=$(python3 "$SERVO_CTL" status | grep -o '"last_result":.*' | head -1)
if echo "$RESULT" | grep -q '"status": "CONVERGED"'; then
    echo "视觉伺服收敛成功"
else
    echo "视觉伺服失败或 HOLD: $RESULT"
    echo "是否继续下降和抓取？按回车继续，Ctrl+C 取消..."
    read
fi

echo ""
echo "步骤 3: 停止伺服节点"
python3 "$SERVO_CTL" quit

echo ""
echo "步骤 4: 下降 + 闭爪 + 抬升"
echo "确认执行？按回车继续，Ctrl+C 取消..."
read
python3 "$GRASP_AFTER" --descend 30 --grip 500 --lift 50 --duration 1.5

echo ""
echo "=== 完成 ==="
echo "日志: $LOG"
