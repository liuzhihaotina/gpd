#!/usr/bin/env bash
# 26_servo_guard.sh — 每集开始前调：位形能读到就静默过；读不到自动重启 ROS 再验。
# 被 collect_manual 的 PRE_EPISODE_HOOK 调用（21 里设置），也可单独跑。
set -uo pipefail
GV="$(cd "$(dirname "$0")/../.." && pwd)"
check() { if [ -n "${SERVO_CHECK_CMD:-}" ]; then eval "$SERVO_CHECK_CMD"; else (cd "$GV" && timeout 60 python3 src/check_servo.py 2>/dev/null | tail -1); fi; }
out=$(check)
case "$out" in
  OK*) exit 0 ;;
esac
echo "  !! 舵机位形读不到 → 自动重启 ROS"
echo "  !! 舵机位形读不到（${out:-无输出}）→ 自动重启 ROS 并重验"
PF_QUIET=1 bash "$GV/src/command/23_collect_preflight.sh" --force-ros --no-home || true
check() { if [ -n "${SERVO_CHECK_CMD:-}" ]; then eval "$SERVO_CHECK_CMD"; else (cd "$GV" && timeout 60 python3 src/check_servo.py 2>/dev/null | tail -1); fi; }
out=$(check)
case "$out" in
  OK*) echo "  ✓ 重启后位形可读"; exit 0 ;;
esac
echo "  !! 重启后仍读不到位形（${out:-无输出}）——这一集先别开始，检查机械臂电源/舵机线"
exit 1
