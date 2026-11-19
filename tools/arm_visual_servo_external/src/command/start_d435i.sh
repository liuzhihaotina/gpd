#!/bin/bash
# 启动 D435i 相机
export ARM_SSH_PASSWORD=$(grep password /ws/tools/arm_visual_servo_external/data/.arm_target.json 2>/dev/null | cut -d'"' -f4)

echo "=== 启动 D435i 相机 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
pkill -f realsense || true
sleep 1
nohup ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  pointcloud.enable:=true \
  enable_color:=true \
  enable_depth:=true \
  > /tmp/d435i.log 2>&1 &
echo \"D435i 启动中，等待 5 秒...\"
sleep 5
ros2 topic list | grep d435i
'"
