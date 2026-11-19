#!/bin/bash
# 纯视觉伺服抓取（跳过 GPD）
set -e
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/pure_servo_$(date +%Y%m%d_%H%M%S).log"

exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) === 纯视觉伺服抓取 ==="
echo "请手动把机械臂移到木块上方 3-5cm，按回车继续..."
read

cd /ws/tools/arm_visual_servo_external/src/command

echo ""
echo "步骤 1: 示教目标"
bash 03_teach.sh

echo ""
echo "步骤 2: 视觉伺服精修"
bash 06_execute_normal.sh

echo ""
echo "步骤 3: 拉取证据"
bash 07_pull.sh

echo ""
echo "步骤 4: 确认执行下降和闭爪？按回车继续，Ctrl+C 取消..."
read

echo "步骤 5: 下降 + 闭爪 + 抬升"
GRASP_AFTER=/ws/tools/arm_visual_servo_external/src/human_direct/grasp_after_servo.py
python3 "$GRASP_AFTER" --descend 30 --grip 500 --lift 50 --duration 1.5

echo ""
echo "=== 日志: $LOG ==="
