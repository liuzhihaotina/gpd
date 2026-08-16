#!/bin/bash
# D435i 点云驱动启动脚本
# 关键: 用 setsid 脱离shell会话,避免节点随终端退出被杀

export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash

setsid ros2 launch realsense2_camera rs_launch.py \
  depth_module.profile:=848x480x30 \
  rgb_camera.profile:=1280x720x30 \
  pointcloud.enable:=true \
  align_depth.enable:=true \
  > /tmp/d435i.log 2>&1 < /dev/null &
disown

echo "D435i 驱动已后台启动 (脱离会话)"
echo "点云 topic: /camera/camera/depth/color/points"
echo "日志: /tmp/d435i.log"
echo ""
echo "验证命令:"
echo "  export ROS_DOMAIN_ID=0"
echo "  ros2 topic hz /camera/camera/depth/color/points"
