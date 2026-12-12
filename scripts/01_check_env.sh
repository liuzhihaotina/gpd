#!/usr/bin/env bash
# 检查仿真依赖是否齐全
set -o pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
init_log 01_check_env
source_env

echo "--- ROS 版本"
echo "ROS_DISTRO=${ROS_DISTRO:-<未设置>}"
ros2 pkg list >/dev/null 2>&1 && echo "ros2 可用（$(ros2 pkg list | wc -l) 个包）" || echo "ros2 不可用"

echo
echo "--- 依赖包检查"
pkgs=(
  robot_state_publisher
  joint_state_publisher
  joint_state_publisher_gui
  xacro
  rviz2
  moveit_ros_move_group
  moveit_configs_utils
  controller_manager
  gazebo_ros
  ros_gz_bridge
  ros_ign_gazebo
  ign_ros2_control
)
missing=()
for p in "${pkgs[@]}"; do
  if [ -d "/opt/ros/humble/share/$p" ]; then
    printf '  %-26s OK\n' "$p"
  else
    printf '  %-26s MISSING\n' "$p"
    missing+=("$p")
  fi
done

echo
echo "--- Ignition Gazebo"
ign gazebo --version 2>/dev/null | head -2 || echo "ign 不可用"

echo
if [ "${#missing[@]}" -eq 0 ]; then
  echo "依赖齐全，可执行 scripts/02_build.sh"
else
  echo "缺少 ${#missing[@]} 个依赖：${missing[*]}"
  echo "可执行 scripts/00_install_deps.sh 安装（需联网）"
fi
