#!/usr/bin/env bash
# RViz 查看模型 + joint_state_publisher_gui 拖动关节
set -o pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
init_log 03_rviz_display
source_env

# 源码里的 launch 用该变量区分「已编译 / 源码目录」两条路径
export need_compile=True

ros2 launch armpi_ultra_description display.launch.py "$@"
