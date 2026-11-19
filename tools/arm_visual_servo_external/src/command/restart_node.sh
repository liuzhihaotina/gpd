#!/bin/bash
# 重启节点强制重新订阅
cd /ws/tools/arm_visual_servo_external/src/human_direct

CTL=./resident_servo_ctl.py

echo "=== 停止节点 ==="
python3 "$CTL" quit

echo ""
echo "=== 等待 2 秒 ==="
sleep 2

echo ""
echo "=== 重新启动节点 ==="
python3 "$CTL" launch

echo ""
echo "=== 检查状态（等待 3 秒）==="
sleep 3
python3 "$CTL" status
