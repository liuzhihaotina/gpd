#!/bin/bash
# 验证读通道补丁在容器里真的生效（不动机械臂，只读 + 假对象单测）
#
# 检查三件事：
#   1. write_fault 闩锁后 read() 会清闩锁、丢旧包、重试一次（不抛异常）
#   2. overflow 闩锁同样自愈
#   3. SDK 层读异常变成返回 None，不再逃进 ROS 服务回调
#
# 用法: bash run_readback_patch_test.sh
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
export ARM_SSH_PASSWORD=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ARM_SSH_PASSWORD)")
TARGET=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ROBOT_SSH_TARGET)")

sshpass -p "$ARM_SSH_PASSWORD" scp -o StrictHostKeyChecking=no \
  "$HERE/test_readback_patch.py" "$TARGET:/tmp/test_readback_patch.py" >/dev/null
sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
  "docker cp /tmp/test_readback_patch.py ArmPiUltra:/tmp/test_readback_patch.py" >/dev/null
sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
  "docker exec -u ubuntu ArmPiUltra python3 /tmp/test_readback_patch.py"
