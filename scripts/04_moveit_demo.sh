#!/usr/bin/env bash
# MoveIt2 demo：规划 + 虚拟控制器（mock_components）
set -o pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
init_log 04_moveit_demo
source_env

ros2 launch armpi_ultra_moveit_config demo.launch.py "$@"
