#!/usr/bin/env bash
# Start D435i ROS2 driver for this workspace. Camera only; no arm commands.
export ROS_DOMAIN_ID=100
# GUI runs as host UID 1000 while driver runs as container root. Force UDP
# transport so Fast DDS does not require cross-user shared-memory access.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/humble/setup.bash
set -euo pipefail

exec ros2 launch realsense2_camera rs_launch.py \
  enable_depth:=true \
  enable_color:=true \
  depth_module.depth_profile:=848x480x30 \
  rgb_camera.color_profile:=848x480x30 \
  align_depth.enable:=true \
  pointcloud.enable:=true \
  spatial_filter.enable:=false \
  temporal_filter.enable:=false \
  hole_filling_filter.enable:=false \
  decimation_filter.enable:=false
