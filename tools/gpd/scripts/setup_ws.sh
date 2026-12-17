#!/bin/bash
# ROS2工作区初始化脚本

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
WS_DIR="$PROJECT_ROOT/deptrum_ws"

echo "=== ROS2工作区初始化 ==="
echo "工作区目录: $WS_DIR"

# 检查ROS2环境
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
    echo "错误: 未找到ROS2 Humble"
    exit 1
fi

source /opt/ros/humble/setup.bash

# 检查软链接
if [ ! -L "$WS_DIR/src/aurora930_ros2_pcd_bridge" ]; then
    echo "创建软链接..."
    ln -sf "$PROJECT_ROOT/aurora930_ros2_pcd_bridge" "$WS_DIR/src/"
fi

# 编译
cd "$WS_DIR"
colcon build --packages-select aurora930_ros2_pcd_bridge

echo ""
echo "完成! 使用方法:"
echo "  source $WS_DIR/install/local_setup.bash"
echo "  ros2 launch aurora930_ros2_pcd_bridge pc2_to_pcd.launch.py"
