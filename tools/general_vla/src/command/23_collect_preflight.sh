#!/usr/bin/env bash
# 23_collect_preflight.sh — 采集前置：一条命令做完开机必做项（幂等，可重复执行）
#
#   bash src/command/23_collect_preflight.sh              # 检查并在必要时兜底启动
#   bash src/command/23_collect_preflight.sh --force-ros  # 强制重启 ROS 两个 launch（先 stop_ros.sh）
#   bash src/command/23_collect_preflight.sh --no-home    # 不动机械臂（只查环境）
#
# 做的事（对应 /home/dir/ws/docs/真机/实际步骤.md 1–44 行）：
#   1. Pi 可达（ssh pi@192.168.1.119）
#   2. 容器内 ROS 话题：/servo_controller（SDK）、/depth_cam/rgb/image_raw（腕部相机）
#      缺哪个就：先 ~/.stop_ros.sh，再后台 ros2 launch 对应包，等话题出现
#   3. 舵机通道 ping + 读位形
#   4. 机械臂回 HOME（id6=500 id5=600 id4=825 id3=110 id2=500；已接近则跳过）
#   5. 本机 D435i（外视角 cam_high）：进程不在就 setsid 起驱动，再探帧
set -uo pipefail
DG=/home/dir/ws/tools/diffusion_grasp
GV_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
PURE=/home/dir/ws/tools/pure_vision_grasp
PI_HOST=${PI_HOST:-192.168.1.119}
PI_USER=${PI_USER:-pi}
export SSHPASS=${ARM_SSH_PASSWORD:-raspberrypi}
CONTAINER=ArmPiUltra
SKIP_HOME=0; FORCE_ROS=0
for a in "$@"; do
  case "$a" in --no-home) SKIP_HOME=1 ;; --force-ros) FORCE_ROS=1 ;; esac
done
FAILED=0
say()  { printf '  %-34s %s\n' "$1" "$2"; }
bad()  { printf '  %-34s \033[31m%s\033[0m\n' "$1" "$2"; FAILED=1; }
good() { printf '  %-34s \033[32m%s\033[0m\n' "$1" "$2"; }

echo "== 采集前置检查（$PI_HOST / $CONTAINER）"

# 1. Pi 可达
if timeout 10 sshpass -e ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=8 \
     "$PI_USER@$PI_HOST" true 2>/dev/null; then
  good "Pi $PI_HOST" "可达"
else
  bad "Pi $PI_HOST" "不可达 —— 开机/换网？检查 .env 的 ROBOT_HOST 或 WiFi"
  exit 1
fi

ctr() {  # ctr '<shell command>'  —— 在容器里跑，带 ROS 环境
  timeout 60 sshpass -e ssh -o BatchMode=yes "$PI_USER@$PI_HOST" \
    "docker exec -u ubuntu -w /home/ubuntu $CONTAINER /bin/zsh -lc 'export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None; \
     source /opt/ros/humble/setup.zsh >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; for _ws in /home/ubuntu/third_party_ros2/third_party_ws/install/local_setup.zsh /home/ubuntu/gpd/deptrum_ws/install/local_setup.zsh; do [ -f \"\$_ws\" ] && source \"\$_ws\" >/dev/null 2>&1; done; $1'"
}
ctr_detach() {  # ctr_detach '<shell command>' —— 后台脱离
  timeout 30 sshpass -e ssh -o BatchMode=yes "$PI_USER@$PI_HOST" \
    "docker exec -d -u ubuntu -w /home/ubuntu $CONTAINER /bin/zsh -lc 'export ROS_DOMAIN_ID=100 need_compile=False CAMERA_TYPE=aurora CHASSIS_TYPE=None; \
     source /opt/ros/humble/setup.zsh >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.zsh >/dev/null 2>&1; for _ws in /home/ubuntu/third_party_ros2/third_party_ws/install/local_setup.zsh /home/ubuntu/gpd/deptrum_ws/install/local_setup.zsh; do [ -f \"\$_ws\" ] && source \"\$_ws\" >/dev/null 2>&1; done; $1'"
}

topics() { ctr 'timeout 8 ros2 topic list 2>/dev/null'; }
wait_topic() {  # wait_topic <topic> <秒>
  local t=$1 n=$2 i=0
  while [ $i -lt "$n" ]; do
    topics | grep -qx "$t" && return 0
    sleep 2; i=$((i+2))
  done
  return 1
}

TOP=$(topics)
NEED_SERVO=1; NEED_CAM=1
grep -qx '/servo_controller'        <<<"$TOP" && NEED_SERVO=0
grep -qx '/depth_cam/rgb/image_raw' <<<"$TOP" && NEED_CAM=0

if [ "$FORCE_ROS" = 1 ] || [ "$NEED_SERVO" = 1 ] || [ "$NEED_CAM" = 1 ]; then
  echo "  → 重启 ROS（stop_ros.sh → sdk + depth_camera 后台启动）"
  ctr 'source ~/.zshrc >/dev/null 2>&1; ~/.stop_ros.sh' >/dev/null 2>&1
  sleep 2
  ctr_detach 'nohup ros2 launch sdk armpi_ultra.launch.py > /tmp/sdk_launch.log 2>&1 &'
  ctr_detach 'nohup ros2 launch peripherals depth_camera.launch.py > /tmp/depth_cam.log 2>&1 &'
  if wait_topic '/servo_controller' 40; then good "/servo_controller (SDK)" "已起"
  else bad "/servo_controller (SDK)" "起不来，看容器 /tmp/sdk_launch.log"; fi
  if wait_topic '/depth_cam/rgb/image_raw' 40; then good "/depth_cam/rgb/image_raw (腕部相机)" "已起"
  else bad "/depth_cam/rgb/image_raw (腕部相机)" "起不来，看容器 /tmp/depth_cam.log"; fi
else
  good "/servo_controller + /depth_cam/rgb/image_raw" "已在跑"
fi

# 3. 舵机通道
PING=$(cd "$PURE" && timeout 40 python3 scripts/step_client.py ping 2>/dev/null | tail -1)
if grep -q PONG <<<"$PING"; then good "step 通道" "PONG"
else bad "step 通道" "${PING:-无响应}"; exit 1; fi

# 3.5 腕部相机是否真的出图（话题存在 ≠ 有帧；刚开机常见）
WF=$(cd "$GV_ROOT" && timeout 60 python3 src/check_wrist_frames.py 2>/dev/null | tail -1)
if [ "$WF" = "OK" ]; then
  good "腕部相机出图" "OK"
else
  echo "  → 腕部相机没帧（${WF:-探测失败}），重启 ROS 一次再验"
  ctr 'source ~/.zshrc >/dev/null 2>&1; ~/.stop_ros.sh' >/dev/null 2>&1
  sleep 2
  ctr_detach 'nohup ros2 launch sdk armpi_ultra.launch.py > /tmp/sdk_launch.log 2>&1 &'
  ctr_detach 'nohup ros2 launch peripherals depth_camera.launch.py > /tmp/depth_cam.log 2>&1 &'
  wait_topic '/depth_cam/rgb/image_raw' 40 || true
  for _ in 1 2 3 4 5 6; do
    sleep 3
    WF=$(cd "$GV_ROOT" && timeout 60 python3 src/check_wrist_frames.py 2>/dev/null | tail -1)
    [ "$WF" = "OK" ] && break
  done
  if [ "$WF" = "OK" ]; then
    good "腕部相机出图（重启后）" "OK"
  else
    echo "  → 仍未出图，交给分级救援（24_camera_rescue.sh）"
    if bash "$GV_ROOT/src/command/24_camera_rescue.sh" --quiet; then
      good "腕部相机出图（分级救援后）" "OK"
    else
      bad "腕部相机出图" "分级救援也失败：按上面的诊断处理（重新插拔相机 / 重启机械臂电源）"
    fi
  fi
fi

# 4. HOME
if [ "$SKIP_HOME" = 0 ]; then
  (cd "$PURE" && timeout 90 python3 - <<'PY'
import sys, time
sys.path.insert(0, 'scripts')
from step_client import StepChannel
HOME = {6: 500, 5: 600, 4: 825, 3: 110, 2: 500}
with StepChannel() as ch:
    # 刚起的通道第一次读位形可能超时（总线静默）——重试几次再判死
    cur, st = {}, {}
    for i in range(6):
        st = ch.call({'cmd': 'state'})
        cur = (st.get('axes') or st.get('after') or st.get('before')) or {}
        if cur:
            break
        time.sleep(0.5)
    if not cur:
        print(f'  HOME  读不到位形（status={st.get("status")} reason={st.get("reason")}）')
        sys.exit(1)
    # 先张爪（ID1 → HOME1=300），再动臂：上一次失败抓取可能把木块留在夹爪里，
    # 带着闭爪回 HOME 会把木块拖走/夹着不动（2026-12-16 用户遇到 ID1=518 开局）。
    cur1 = int(cur.get('1', cur.get(1, 300)))
    if abs(cur1 - 300) > 25:
        r1 = ch.call({'cmd': 'open', 'to': 300, 'tolerance': 25})
        got1 = (r1.get('after') or {}).get('1')
        if got1 is None:
            st1 = ch.call({'cmd': 'state'})
            got1 = ((st1.get('axes') or {}) or {}).get('1')
        print(f'  {"张爪 ID1 → 300":34s} {cur1} → {got1}', flush=True)
        if got1 is not None:
            cur['1'] = got1
    delta = {k: v - int(cur[str(k)] if str(k) in cur else cur[k]) for k, v in HOME.items()}
    far = {k: v for k, v in delta.items() if abs(v) > 15}
    if not far:
        print(f'  {"HOME  已在位":34s} {cur}')
        sys.exit(0)
    # 开机时臂在断电坠落后的位姿，离 HOME 远；用「小步+慢速+多轮」温和归位，
    # 避免一次性大 delta 快速甩臂（那会加剧开机呜呜/齿轮冲击）。
    ok = False
    for rnd in range(4):
        r = ch.call({'cmd': 'apply', 'deltas': {str(k): v for k, v in far.items()},
                     'max_step': 120, 'tolerance': 12, 'duration': 2.5, 'timeout_s': 25})
        ok = r.get('ok')
        after = r.get('after') or {}
        if not after:
            break
        far = {k: v - int(after[str(k)] if str(k) in after else after[k])
               for k, v in HOME.items()}
        far = {k: v for k, v in far.items() if abs(v) > 12}
        if not far:
            ok = True
            break
        time.sleep(0.3)
    print(f'  {"HOME  已归位(温和)" if ok else "HOME  归位失败":34s} {after or r}')
    sys.exit(0 if ok else 1)
PY
  ) || bad "机械臂 HOME" "见上行输出"
else
  say "机械臂 HOME" "跳过（--no-home）"
fi

# 5. 本机 D435i（外视角）
if pgrep -f '[r]ealsense2_camera_node' >/dev/null || pgrep -f '[r]s_launch.py' >/dev/null; then
  D435_STATE=已在跑
else
  setsid nohup bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh > /tmp/d435i_start.log 2>&1 &
  D435_STATE=已启动
  sleep 10
fi
PROBE=$(cd "$DG" && ROS_DOMAIN_ID=100 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
        timeout 40 python3 scripts/ext_cam.py --probe --color red 2>&1 | grep -E 'frame [0-9]+x|no frame' | head -1)
if grep -q 'frame [0-9]' <<<"$PROBE" >/dev/null 2>&1; then
  good "D435i 外视角（$D435_STATE）" "${PROBE}"
else
  bad "D435i 外视角" "${PROBE:-无输出}  看 /tmp/d435i_start.log"
fi

# 6. 深度（第三图像槽 cam_right_wrist 靠它；没深度就退化成腕部图，训练分布会偏）
DP=$(cd "$DG" && ROS_DOMAIN_ID=100 FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
     timeout 40 python3 scripts/ext_cam.py --out /tmp/pf_ext.jpg --depth /tmp/pf_depth.npz 2>&1 | tail -1)
if [ -f /tmp/pf_depth.npz ] && [ -f /tmp/pf_depth_rgb.png ]; then
  good "D435i 深度（cam_right_wrist 槽）" "${DP:-ok}"
else
  bad "D435i 深度" "${DP:-没取到}  缺深度 → 第三槽会退化成腕部图"
fi

echo
if [ "$FAILED" = 0 ]; then
  if [ "${PF_QUIET:-0}" = "1" ]; then
    echo "== 前置全过"
  else
    echo "== 前置全过，可以采集："
    echo "   bash $DG/../general_vla/src/command/21_collect_task.sh place_side red_block_30mm green_block_30mm 10"
  fi
else
  echo "== 有项目未通过，先按上面提示修（重跑本脚本幂等）"
  exit 1
fi
