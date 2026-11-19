#!/bin/bash
# 确认相机硬件
export ARM_SSH_PASSWORD=$(grep password /ws/tools/arm_visual_servo_external/data/.arm_target.json 2>/dev/null | cut -d'"' -f4)

echo "=== 检查 USB 相机设备 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
ls -l /dev/video* 2>/dev/null || echo \"无 video 设备\"
'"

echo ""
echo "=== 检查 RealSense 设备 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
lsusb | grep -i intel || echo \"无 Intel RealSense 设备\"
'"

echo ""
echo "=== 检查相机驱动进程 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
ps aux | grep -E \"(camera|realsense)\" | grep -v grep || echo \"无相关进程\"
'"

echo ""
echo "=== 检查 /depth_cam/ 话题的帧率 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
timeout 5s ros2 topic hz /depth_cam/rgb/image_raw 2>&1 | head -5
'"
