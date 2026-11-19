#!/bin/bash
# 明早第一步：确认 D435i 话题状态
export ARM_SSH_PASSWORD=$(grep password /ws/tools/arm_visual_servo_external/data/.arm_target.json 2>/dev/null | cut -d'"' -f4)

echo "=== 检查 D435i 进程 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
ps aux | grep -E \"(realsense|rs_)\" | grep -v grep || echo \"D435i 进程未运行\"
'"

echo ""
echo "=== 列出所有相机话题 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
ros2 topic list | grep -E \"(camera|image)\" || echo \"无相机话题\"
'"

echo ""
echo "=== 测试图像话题（3 秒）==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
timeout 3s ros2 topic echo /camera/camera/color/image_raw --once 2>&1 | head -5 || echo \"无数据\"
'"

echo ""
echo "=== 检查话题频率（5 秒）==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
timeout 5s ros2 topic hz /camera/camera/color/image_raw 2>&1 | head -8
'"
