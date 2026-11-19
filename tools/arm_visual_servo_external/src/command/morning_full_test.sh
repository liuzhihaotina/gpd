#!/bin/bash
# 明早完整流程：D435i + 节点 + 抓取
set -e

echo "=== 步骤 1: 检查 D435i ==="
bash /ws/tools/arm_visual_servo_external/src/command/debug_d435i.sh

echo ""
echo "=== 如果 D435i 无数据，执行步骤 2 重启 ==="
read -p "需要重启 D435i？(y/n) " -n 1 -r
echo
if [[ $REPLY =~ ^[Yy]$ ]]; then
  bash /ws/tools/arm_visual_servo_external/src/command/restart_d435i.sh
fi

echo ""
echo "=== 步骤 3: 重启视觉伺服节点 ==="
bash /ws/tools/arm_visual_servo_external/src/command/restart_node.sh

echo ""
echo "=== 步骤 4: 执行完整抓取流程 ==="
bash /ws/tools/arm_visual_servo_external/src/command/11_pure_visual_servo_grasp.sh
