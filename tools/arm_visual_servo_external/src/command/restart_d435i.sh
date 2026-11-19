#!/bin/bash
# 明早第二步：在容器内重启 D435i
export ARM_SSH_PASSWORD=$(grep password /ws/tools/arm_visual_servo_external/data/.arm_target.json 2>/dev/null | cut -d'"' -f4)

echo "=== 停止所有 D435i 进程 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
pkill -9 -f realsense || echo \"无残留进程\"
sleep 2
'"

echo ""
echo "=== 启动 D435i（容器内）==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
nohup ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true \
  pointcloud.enable:=false \
  enable_color:=true \
  enable_depth:=true \
  depth_module.profile:=640x480x30 \
  rgb_camera.profile:=640x480x30 \
  > /tmp/d435i_restart.log 2>&1 &
echo \"D435i 启动中...\"
sleep 6
'"

echo ""
echo "=== 验证话题 ==="
sshpass -p "$ARM_SSH_PASSWORD" ssh pi@192.168.43.185 "docker exec -u ubuntu ArmPiUltra bash -c '
export ROS_DOMAIN_ID=100
source /opt/ros/humble/setup.bash
ros2 topic list | grep camera
timeout 3s ros2 topic hz /camera/camera/color/image_raw 2>&1 | head -5
'"
