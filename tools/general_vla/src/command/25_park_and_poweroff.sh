#!/usr/bin/env bash
# 25_park_and_poweroff.sh — 关机前的收尾（让「直接拨开关」变安全）
#
#   bash src/command/25_park_and_poweroff.sh            # 只做收尾，然后提示你可以拨开关
#   bash src/command/25_park_and_poweroff.sh --poweroff # 收尾 + 优雅 halt（之后仍需拨开关断舵机电源）
#   bash src/command/25_park_and_poweroff.sh --dry-run  # 只看会做什么
#
# 做五件事：
#   1. 挡住忙时误操作：本机有采集/推理进程在跑就拒绝执行
#   2. 关 D435i 驱动（先检查活着；活着才 SIGTERM，不 kill -9）
#   3. 停容器里的 ROS 节点（stop_ros.sh）：Aurora 相机 + SDK 不再写日志、放开 USB
#   4. sync：把脏页刷到 SD 卡（这是"直接拨开关"最大的风险来源）
#   5. 给出下一步提示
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

stop_d435i() {
  # 先看活着没有；活着才动。SIGTERM 温和停，不 kill -9（按"先问再强杀"的规矩）。
  # 进程名被内核截到 15 字符：node 的 comm 是 realsense2_came；launcher 的 comm 是 ros2，
  # 所以 launcher 用「node 的父进程」+ 模式兜底来找，避免误伤命令行里带同名词的 shell。
  local node_pids launch_pids pid pp pids alive i
  node_pids=$(pgrep -x realsense2_came | tr '\n' ' ' | sed 's/ *$//')
  launch_pids=""
  for pid in $node_pids; do
    pp=$(ps -o ppid= -p "$pid" 2>/dev/null | tr -d ' ')
    if [ -n "$pp" ] && [ "$pp" != "1" ]; then launch_pids="$launch_pids $pp"; fi
  done
  for pid in $(pgrep -f '[r]os2 launch realsense2_camera' 2>/dev/null); do
    # 只认 comm=ros2 的（真正的 ros2 launcher），不误伤命令行里带同样字符串的 shell
    if [ "$(cat "/proc/$pid/comm" 2>/dev/null)" = "ros2" ]; then launch_pids="$launch_pids $pid"; fi
  done
  pids=$(printf '%s\n%s\n' "$node_pids" "$launch_pids" | tr ' ' '\n' | grep -E '^[0-9]+$' | sort -u | tr '\n' ' ' | sed 's/ *$//')

  if [ -z "${pids:-}" ]; then
    say "D435i 驱动：没在跑（跳过）"
    return 0
  fi
  if [ "$DRY" = 1 ]; then
    say "[dry] D435i 在跑（PID: $pids）→ 会发 SIGTERM"
    return 0
  fi
  say "D435i 驱动在跑（PID: $pids）→ SIGTERM"
  pkill -TERM -x realsense2_came 2>/dev/null
  for pid in $launch_pids; do
    [ -n "$pid" ] && kill -TERM "$pid" 2>/dev/null
  done
  for i in 1 2 3 4 5 6; do
    sleep 1
    if ! pgrep -x realsense2_came >/dev/null && ! pgrep -f '[r]os2 launch realsense2_camera' >/dev/null; then break; fi
  done
  alive=$(pgrep -x realsense2_came | tr '\n' ' ' | sed 's/ *$//')
  alive_l=$(pgrep -f '[r]os2 launch realsense2_camera' 2>/dev/null | while read -r pp2; do
              [ "$(cat "/proc/$pp2/comm" 2>/dev/null)" = "ros2" ] && echo "$pp2"; done | tr '\n' ' ' | sed 's/ *$//')
  if [ -z "${alive:-}" ] && [ -z "${alive_l:-}" ]; then
    say "D435i 已退出（设备还在 USB 上，不拔）"
  else
    say "!! D435i 6 秒后仍在（node: ${alive:-无} / launcher: ${alive_l:-无}）"
    say "   不自动 kill -9；要强杀请手动：kill -9 ${alive:-} ${alive_l:-}"
  fi
}

echo "== 关机收尾"

# 1. 忙时挡一下
BUSY=$(pgrep -af 'collect_manual|21_collect_task|eval_pi05|serve_policy|run_v2' | grep -v pgrep | head -3)
if [ -n "$BUSY" ]; then
  echo "  ✗ 本机还有采集/推理进程在跑，先等它结束或手动停："
  echo "$BUSY" | sed 's/^/    /'
  exit 1
fi
say "本机无采集/推理进程"

if ! host true 2>/dev/null; then
  say "✗ Pi $PI_HOST 连不上（关机前还是先确认一下，别带着脏页断电）"
  exit 1
fi

# 1.5 关 D435i（先检查活着才动）
stop_d435i

# 2. 停容器 ROS
if [ "$DRY" = 1 ]; then
  say "[dry] 会在容器执行 ~/.stop_ros.sh"
else
  ctr 'source ~/.zshrc >/dev/null 2>&1; ~/.stop_ros.sh' >/dev/null 2>&1 || true
  # stop_ros.sh 的退出码不可靠（pkill 没打到也返回 1）；改看话题是否真的没了
  n_topic=$(ctr 'timeout 8 ros2 topic list 2>/dev/null | grep -cE "servo_controller|depth_cam" || true' 2>/dev/null | tr -d '[:space:]')
  if [ "${n_topic:-0}" = "0" ]; then
    say "已停 ROS 节点（sudo 话题 0；残留 defunct 进程无害）"
  else
    say "!! 还有 ${n_topic} 个 ROS 话题活着（stop_ros 没停干净；不影响断电，但说明有进程没退）"
  fi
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
    host "echo '$SSHPASS' | sudo -S systemctl poweroff --no-block" 2>/dev/null
    rc=$?
    # 连接会随关机断开（ssh 255），不算失败
    if [ "$rc" = 0 ] || [ "$rc" = 255 ]; then
      # 不再盲等 10 秒：轮询 Pi 是否真的停了（最多 25 秒）
      i=0
      while [ "$i" -lt 25 ]; do
        sleep 1; i=$((i + 1))
        if ! timeout 4 sshpass -e ssh -o BatchMode=yes -o ConnectTimeout=2 "$PI_USER@$PI_HOST" true 2>/dev/null; then
          say "Pi 已停机（等了 ${i} 秒）→ 现在拨开关断舵机电源"
          exit 0
        fi
      done
      say "!! 25 秒后 Pi 还在响应（关机没生效）→ 检查后手动处理，别直接拨开关"
      exit 1
    else
      say "!! shutdown 调用失败（ssh rc=$rc）—— Pi 没停；先手动确认再断电"
      exit 1
    fi
  fi
fi

cat <<'EOF'

  现在可以拨开关了。顺序建议：
    1) 先确认机械臂不是悬空/高位（舵机断电会失去扭矩，臂会往下掉）
    2) 拨开关断电
  下次开机后照常跑采集脚本，前置会自动 stop_ros + 起驱动 + 验帧
EOF
