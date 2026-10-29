#!/bin/bash
# ⚠️ 已废弃：这个思路是错的，勿用。见 14_patch_readback_recoverable.sh
#
# 失败原因（2026-10-29 13:59 实测）：
#   源码树 src/.../ros_robot_controller_sdk.py 与 install 里真正运行的
#   ros_robot_controller_sdk.py **不是同一条分支**。install 版多了
#   diagnostic_readback / bounded_readback / DriverOwnedServoReadback，
#   节点用 Board(diagnostic_readback=...) 构造；用源码版整文件覆盖会
#       TypeError: Board.__init__() got an unexpected keyword argument 'diagnostic_readback'
#   节点直接起不来（脚本已按设计自动回滚）。
#
# 真实根因是 DriverOwnedServoReadback 的故障闩锁 + 服务回调不捕获异常，
# 处理方式见 14_patch_readback_recoverable.sh。
# ---------------------------------------------------------------------------
# 部署 SDK 读通道补丁（修复舵机读位置永久阻塞）
#
# 症状：
#   - GetBusServoState 服务可发现，但永远不应答（3 s 超时）
#   - /controller_manager/servo_states 不再发布
#   - 进程都在，ros2 node list 里却看不到 sdk 节点
#   - 一旦发生，客户端重试多少次都没用，只能重拉栈
#
# 根因：
#   实际运行的 install 副本仍是旧版 ros_robot_controller_sdk.py，其中
#       data = self.bus_servo_queue.get(block=True)      # 没有 timeout
#   只要有一个应答包丢失/被别的读者抢先，读取线程就永久阻塞，
#   于是 get_state 回调永不返回，整个节点读通道死掉。
#
#   源码树 src/.../ros_robot_controller_sdk.py 早已打好补丁（2026-10-28）：
#       data = self.bus_servo_queue.get(timeout=0.05) + 截止时间 + 应答匹配
#   但从未重新 build/install，所以补丁一直没生效。
#
# 本脚本做的事：
#   1. 备份 install 里的旧文件
#   2. 用已打补丁的源码覆盖它（纯 python，无需 colcon build）
#   3. 重拉 sdk 栈
#   4. 连续读 10 次位置验证；失败自动回滚
#
# 用法：
#   bash 13_deploy_sdk_patch.sh            # 部署 + 验证
#   bash 13_deploy_sdk_patch.sh --rollback # 只回滚到最近一次备份
set -u
LOG_DIR=/ws/tools/arm_visual_servo_external/log
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/sdk_patch_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG") 2>&1
echo "=== $(date) 部署 SDK 读通道补丁 ==="

export ARM_SSH_PASSWORD=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ARM_SSH_PASSWORD)")
TARGET=$(python3 -c "
import sys; sys.path.insert(0,'/ws/docs/真机/tmp/commands')
import command_config as c; print(c.ROBOT_SSH_TARGET)")

HERE=$(cd "$(dirname "$0")" && pwd)
CONTAINER=ArmPiUltra
INST=/home/ubuntu/ros2_ws/install/ros_robot_controller/lib/python3.10/site-packages/ros_robot_controller/ros_robot_controller_sdk.py
SRC=/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py

dshell() {   # 在容器里以 ubuntu 用户执行
  sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
    "docker exec -u ubuntu $CONTAINER /bin/bash -lc '$1'"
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

verify_reads() {   # 连续读 10 次，全部成功才算好
  echo "--- 连续读 10 次位置 ---"
  dshell 'export ROS_DOMAIN_ID=100; source /home/ubuntu/ros2_ws/install/setup.bash 2>/dev/null; python3 /tmp/verify_reads.py'
}

if [ "${1:-}" = "--rollback" ]; then
  echo "--- 回滚到最近一次备份 ---"
  dshell "LAST=\$(ls -t $INST.bak_* 2>/dev/null | head -1); echo \"备份: \$LAST\";
          [ -n \"\$LAST\" ] && cp -p \"\$LAST\" $INST && echo 已回滚 || echo 没有备份"
  restart_stack
  verify_reads
  exit 0
fi

# 验证脚本传进容器（每次部署都覆盖，保证是最新版）
sshpass -p "$ARM_SSH_PASSWORD" scp -o StrictHostKeyChecking=no "$HERE/verify_reads.py" \
  "$TARGET:/tmp/verify_reads.py" >/dev/null
sshpass -p "$ARM_SSH_PASSWORD" ssh -o StrictHostKeyChecking=no "$TARGET" \
  "docker cp /tmp/verify_reads.py $CONTAINER:/tmp/verify_reads.py" >/dev/null

echo "--- 0. 现状 ---"
dshell "grep -n 'bus_servo_queue.get' $INST | head -3; echo '---'; grep -n 'bus_servo_queue.get' $SRC | head -3"

STAMP=$(date +%Y%m%d_%H%M%S)
echo "--- 1. 备份 install 旧文件 ---"
dshell "cp -p $INST $INST.bak_$STAMP && ls -l $INST.bak_$STAMP"

echo "--- 2. 用打补丁的源码覆盖 ---"
dshell "cp -p $SRC $INST && chown ubuntu:ubuntu $INST && ls -l $INST && grep -n 'bus_servo_queue.get' $INST | head -3"

echo "--- 3. 重拉 sdk 栈 ---"
restart_stack

echo "--- 4. 验证 ---"
if verify_reads; then
  echo
  echo "补丁生效。之后不会再出现「服务可发现但不应答」的永久阻塞。"
  echo "（瞬时静默仍可能发生，靠 read_axes 3 次重试覆盖。）"
  echo "回滚：bash $0 --rollback"
  echo "备份保留在 $INST.bak_$STAMP"
else
  echo
  echo "!! 验证失败，自动回滚"
  dshell "cp -p $INST.bak_$STAMP $INST && echo 已恢复旧文件"
  restart_stack
  echo "已回滚到部署前状态。日志: $LOG"
  exit 3
fi
echo "=== 日志: $LOG ==="
