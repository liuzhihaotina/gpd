#!/usr/bin/env bash
# 25_park_and_poweroff.sh — 关机前的收尾（让「直接拨开关」变安全）
#
#   bash src/command/25_park_and_poweroff.sh            # 只做收尾，然后提示你可以拨开关
#   bash src/command/25_park_and_poweroff.sh --poweroff # 收尾 + 优雅 halt（之后仍需拨开关断舵机电源）
#   bash src/command/25_park_and_poweroff.sh --dry-run  # 只看会做什么
#
# 做四件事：
#   1. 挡住忙时误操作：本机有采集/推理进程在跑就拒绝执行
#   2. 停 ROS 节点（stop_ros.sh）：让驱动/控制器不再写日志、不再占 USB
#   3. sync：把脏页刷到 SD 卡（这是"直接拨开关"最大的风险来源）
#   4. 报告还能省多少秒 + 给出下一步
#
# 不动机械臂：臂的位姿由你决定（放下、别悬空即可）。舵机断电会失去扭矩，臂会往下掉。
set -uo pipefail
PI_HOST=${PI_HOST:-192.168.1.119}
PI_USER=${PI_USER:-pi}
export SSHPASS=${ARM_SSH_PASSWORD:-raspberrypi}
CONTAINER=ArmPiUltra
MODE=park
DRY=0
for a in "$@"; do
  case "$a" in
    --poweroff) MODE=poweroff ;;
    --dry-run)  DRY=1 ;;
  esac
done
say() { printf '  %s\n' "$*"; }

ctr() {
  timeout 60 sshpass -e ssh -o BatchMode=yes "$PI_USER@$PI_HOST" \
    "docker exec -u ubuntu -w /home/ubuntu $CONTAINER /bin/zsh -lc 'export ROS_DOMAIN_ID=100; \
     source /opt/ros/humble/setup.zsh >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; $1'"
}
host() { timeout 60 sshpass -e ssh -o BatchMode=yes "$PI_USER@$PI_HOST" "$1"; }

echo "== 关机收尾"

# 1. 忙时挡一下
BUSY=$(pgrep -af 'collect_manual|21_collect_task|eval_pi05|serve_policy|run_v2' | grep -v pgrep | head -3)
if [ -n "$BUSY" ]; then
  echo "  ✗ 本机还有采集/推理进程在跑，先等它结束或手动停："
  echo "$BUSY" | sed 's/^/    /'
  exit 1
fi
say "本机无采集/推理进程"

# 2. 停 ROS
if [ "$DRY" = 1 ]; then
  say "[dry] 会在容器执行 ~/.stop_ros.sh"
else
  ctr 'source ~/.zshrc >/dev/null 2>&1; ~/.stop_ros.sh' >/dev/null 2>&1 && say "已停 ROS 节点（stop_ros.sh）" || say "stop_ros.sh 返回非 0（可能本来就没起）"
fi

# 3. sync（关键：脏页最多可滞留 30 s）
if [ "$DRY" = 1 ]; then
  say "[dry] 会 sync 主机 + 容器"
else
  host 'sync' && say "主机 sync 完成"
  ctr 'sync' >/dev/null 2>&1 && say "容器 sync 完成"
fi

# 4. 可选：优雅 halt
if [ "$MODE" = poweroff ]; then
  if [ "$DRY" = 1 ]; then
    say "[dry] 会执行 sudo shutdown -h now（Pi 停机，舵机电源仍需拨开关）"
  else
    say "执行 shutdown -h now（Pi 会停，屏幕/网络会断）"
    host "echo '$SSHPASS' | sudo -S shutdown -h now" || say "shutdown 调用失败（sudo 需要密码？）"
    exit 0
  fi
fi

cat <<'EOF'

  现在可以拨开关了。顺序建议：
    1) 先确认机械臂不是悬空/高位（舵机断电会失去扭矩，臂会往下掉）
    2) 拨开关断电
  下次开机后照常跑采集脚本，前置会自动 stop_ros + 起驱动 + 验帧
EOF
