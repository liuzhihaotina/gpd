#!/usr/bin/env bash
# Ignition Gazebo 空场景 + 机械臂（empty.sdf）
set -o pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
init_log 05_gazebo_empty
source_env

ros2 launch robot_gazebo worlds.launch.py world_name:=empty "$@"
