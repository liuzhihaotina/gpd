#!/usr/bin/env bash
# 安装 MoveIt2 / Gazebo / ros2_control 依赖（Ubuntu 22.04 + ROS 2 Humble）
# 说明：改动系统环境，先看 01_check_env.sh 输出再决定是否执行
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
init_log 00_install_deps

sudo apt update
sudo apt install -y \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-moveit \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-ros-gz-bridge \
  ros-humble-ros-ign-gazebo \
  ros-humble-ign-ros2-control

echo "== 安装完成，重新执行 scripts/01_check_env.sh 验证"
