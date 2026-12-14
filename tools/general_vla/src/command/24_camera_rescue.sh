#!/usr/bin/env bash
# 24_camera_rescue.sh — 腕部相机「怎么都不出图」时的分级兜底（被 23 前置调用，也可单独跑）
#
#   bash src/command/24_camera_rescue.sh            # 分级排查与恢复，最多 3 轮
#   bash src/command/24_camera_rescue.sh --quiet    # 只做恢复，少打印
#
# 分级策略（每级做完都真拿一帧验证，成功即停）：
#   L1 重启 ROS 两个 launch（stop_ros → sdk + depth_camera）         ← 解决绝大多数刚开机问题
#   L2 清掉残留的 driver/launch 进程后只重启 depth_camera            ← 解决"设备被旧进程占着"
#   L3 等一下再看（USB 枚举慢）＋ 打印诊断：lsusb 是否有 Aurora、
#      /dev/video* 是否在、日志尾巴                                     ← 需要人插手时给出证据
#
# 退出码 0 = 有帧；1 = 仍无帧（附诊断）
set -uo pipefail
GV_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
DG=/home/dir/ws/tools/diffusion_grasp
PI_HOST=${PI_HOST:-192.168.1.119}
PI_USER=${PI_USER:-pi}
export SSHPASS=${ARM_SSH_PASSWORD:-raspberrypi}
CONTAINER=ArmPiUltra
QUIET=0
[ "${1:-}" = "--quiet" ] && QUIET=1
say() { [ "$QUIET" = 1 ] || printf '  %s\n' "$*"; }

ctr() {
  timeout 60 sshpass -e ssh -o BatchMode=yes "$PI_USER@$PI_HOST" \
    "docker exec -u ubuntu -w /home/ubuntu $CONTAINER /bin/zsh -lc 'export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None; \
     source /opt/ros/humble/setup.zsh >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; for _ws in /home/ubuntu/third_party_ros2/third_party_ws/install/local_setup.zsh /home/ubuntu/gpd/deptrum_ws/install/local_setup.zsh; do [ -f \"\$_ws\" ] && source \"\$_ws\" >/dev/null 2>&1; done; $1'"
}
ctr_detach() {
  timeout 30 sshpass -e ssh -o BatchMode=yes "$PI_USER@$PI_HOST" \
    "docker exec -d -u ubuntu -w /home/ubuntu $CONTAINER /bin/zsh -lc 'export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None; \
     source /opt/ros/humble/setup.zsh >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; for _ws in /home/ubuntu/third_party_ros2/third_party_ws/install/local_setup.zsh /home/ubuntu/gpd/deptrum_ws/install/local_setup.zsh; do [ -f \"\$_ws\" ] && source \"\$_ws\" >/dev/null 2>&1; done; $1'"
}
frames_ok() {
  local r
  r=$(cd "$GV_ROOT" && timeout 60 python3 src/check_wrist_frames.py 2>/dev/null | tail -1)
  [ "$r" = "OK" ]
}
wait_frames() {  # 最多等 N 秒
  local n=${1:-30} i=0
  while [ "$i" -lt "$n" ]; do frames_ok && return 0; sleep 3; i=$((i+3)); done
  return 1
}

# ── L0：已经好了就别动（2026-12-14：本脚本曾把好的相机关掉）
if frames_ok; then say "L0 腕部已有帧，不做任何恢复"; exit 0; fi

# ── L1：整组重启 ROS
say "L1 重启 ROS（stop_ros → sdk + depth_camera）"
ctr 'source ~/.zshrc >/dev/null 2>&1; ~/.stop_ros.sh' >/dev/null 2>&1
sleep 2
ctr_detach 'nohup ros2 launch sdk armpi_ultra.launch.py > /tmp/sdk_launch.log 2>&1 &'
ctr_detach 'nohup ros2 launch peripherals depth_camera.launch.py > /tmp/depth_cam.log 2>&1 &'
if wait_frames 45; then say "L1 成功"; exit 0; fi
say "L1 失败"

# ── L2：清残留进程，只重启相机
say "L2 清掉残留的 driver/launch 进程，只重启 depth_camera"
ctr 'pkill -f "deptrum-ros-driver-aurora930" 2>/dev/null; pkill -f "depth_camera.launch.py" 2>/dev/null; sleep 2; true' >/dev/null 2>&1
sleep 2
ctr_detach 'nohup ros2 launch peripherals depth_camera.launch.py > /tmp/depth_cam.log 2>&1 &'
if wait_frames 45; then say "L2 成功"; exit 0; fi
say "L2 失败"

# ── L3：等 USB 枚举 + 打印诊断
say "L3 再等 20 s 并收集诊断"
sleep 20
if wait_frames 30; then say "L3 成功（USB 枚举慢）"; exit 0; fi

echo "  ✗ 腕部相机仍无帧，诊断如下（需要人插手）："
ctr 'echo "  Aurora 设备: $(lsusb 2>/dev/null | grep -i aurora || echo 未发现)"; \
     echo "  video 节点: $(ls /dev/video* 2>/dev/null | wc -l) 个"; \
     echo "  driver 进程: $(pgrep -fc "aurora930_node" 2>/dev/null || echo 0)"; \
     echo "  --- /tmp/depth_cam.log 尾巴 ---"; tail -6 /tmp/depth_cam.log 2>/dev/null' 2>&1 | sed 's/^/  /'
cat >&2 <<'EOF'
  如果 Aurora 设备「未发现」：USB 松了 → 重新插拔相机，再跑一次本脚本
  如果 driver 进程 >1：有旧实例占着 → 本脚本 L2 已尝试清理，仍不行就重启机械臂电源
  如果日志报 "device busy"/"open failed"：另一个进程占了相机（可能别的会话在用）
EOF
exit 1
