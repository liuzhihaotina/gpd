#!/bin/bash
# 让 SDK 读通道故障可自愈（替换 13 号脚本的错误思路）
#
# 13_deploy_sdk_patch.sh 失败原因：源码树里的 ros_robot_controller_sdk.py 与
# install 里实际运行的不是同一条分支（install 版有 diagnostic_readback /
# bounded_readback / DriverOwnedServoReadback，源码版没有），整文件覆盖会
# TypeError 起不来。所以改成**在 install 副本上做定点小补丁**。
#
# 本脚本改两处：
#   1. driver_owned_servo_readback.py：write_fault / overflow 闩锁后可自愈
#      （清闩锁 + 丢掉旧包 + 重试一次；读查询幂等，安全）
#   2. ros_robot_controller_sdk.py：读操作异常不再向外抛，返回 None
#      （异常逃进 ROS 服务回调会导致「服务可发现但永不应答」）
#
# 流程：备份 → 打补丁 → 语法检查 → 重拉 sdk 栈 → 连读 10 次 → 失败自动回滚
#
# 用法：
#   bash 14_patch_readback_recoverable.sh
#   bash 14_patch_readback_recoverable.sh --check      # 只看补丁状态
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/readback_patch_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) 读通道可自愈补丁 ==="

export ARM_SSH_PASSWORD=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ARM_SSH_PASSWORD)")
TARGET=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ROBOT_SSH_TARGET)")

CONTAINER=ArmPiUltra
PKG=/home/ubuntu/ros2_ws/install/ros_robot_controller/lib/python3.10/site-packages/ros_robot_controller

dshell() {
  sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
    "docker exec -u ubuntu $CONTAINER /bin/bash -lc '$1'"
}

push() {   # push <本地文件> <容器路径>
  sshpass -p "$ARM_SSH_PASSWORD" scp -o StrictHostKeyChecking=no "$1" "$TARGET:/tmp/$(basename "$1")" >/dev/null
  sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
    "docker cp /tmp/$(basename "$1") $CONTAINER:$2" >/dev/null
}

restart_stack() {
  echo "--- 停 sdk 栈（保留 depth_camera） ---"
  sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
    "docker exec -u ubuntu $CONTAINER /bin/bash -lc '
       pkill -TERM -f \"[r]os2 launch sdk\"; sleep 2
       for p in \$(pgrep -f \"[r]os_robot_controller|[s]ervo_controller|[k]inematics\"); do kill -TERM \$p 2>/dev/null; done
       sleep 3; echo stopped'"
  echo "--- 重拉 sdk 栈 ---"
  sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
    "docker exec -d -u ubuntu -w /home/ubuntu $CONTAINER /bin/bash -lc \
       'export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None; \
        source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; \
        exec ros2 launch sdk armpi_ultra.launch.py > /tmp/armpi_recover.log 2>&1'"
  sleep 18
  dshell 'tail -3 /tmp/armpi_recover.log'
}

verify_reads() {
  dshell 'export ROS_DOMAIN_ID=100; source /home/ubuntu/ros2_ws/install/setup.bash 2>/dev/null; python3 /tmp/verify_reads.py'
}

push "$HERE/verify_reads.py" /tmp/verify_reads.py
push "$HERE/patch_readback_recoverable.py" /tmp/patch_readback_recoverable.py
push "$HERE/apply_readback_patch.sh" /tmp/apply_readback_patch.sh

echo "--- 0. 补丁前状态 ---"
dshell "python3 /tmp/patch_readback_recoverable.py --check"

if [ "${1:-}" = "--check" ]; then
  exit 0
fi

STAMP=$(date +%Y%m%d_%H%M%S)
echo "--- 1. 备份两个 install 文件 ---"
dshell "for f in driver_owned_servo_readback.py ros_robot_controller_sdk.py; do
          cp -p $PKG/\$f $PKG/\$f.bak_$STAMP && echo \"备份 \$f -> \$f.bak_$STAMP\";
        done"

echo "--- 2. 打补丁 ---"
if ! dshell 'bash /tmp/apply_readback_patch.sh'; then
  echo "!! 打补丁或语法检查失败，回滚"
  dshell "for f in driver_owned_servo_readback.py ros_robot_controller_sdk.py; do cp -p $PKG/\$f.bak_$STAMP $PKG/\$f; done && echo 已回滚"
  exit 3
fi

echo "--- 3. 重拉 sdk 栈 ---"
restart_stack

echo "--- 4. 验证：连读 10 次 ---"
if verify_reads; then
  echo
  echo "补丁生效。之后读通道出错会自愈，不会再出现「服务可发现但永不应答」。"
  echo "回滚: for f in driver_owned_servo_readback.py ros_robot_controller_sdk.py; do"
  echo "        cp -p $PKG/\$f.bak_$STAMP $PKG/\$f; done 然后重拉 sdk 栈"
else
  echo
  echo "!! 验证失败，自动回滚"
  dshell "cd $PKG && for f in driver_owned_servo_readback.py ros_robot_controller_sdk.py; do
            chmod u+w \$f; cp -p \$f.bak_$STAMP \$f; done; ls -l *bak_$STAMP | head -2; echo 已回滚"
  restart_stack
  exit 3
fi
echo "=== 日志: $LOG ==="
