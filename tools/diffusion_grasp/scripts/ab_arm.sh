#!/usr/bin/env bash
# 单臂跑 n 集：切一次服务，然后逐集问位置，适合"补跑漏掉的两集"或"只跑一臂"。
#
#   ./scripts/ab_arm.sh ours20a/29999 2        # A 臂补 2 集
#   ./scripts/ab_arm.sh ours20b/29999 9        # B 臂跑 9 集
#   ./scripts/ab_arm.sh ours20a/29999 2 --dry  # 只看计划
#
# 与 ab_9point.sh 的区别：不切模型、不配对、不汇总，只按顺序跑 n 集。
# 位置提示按 上→中→下 × 左→中→右 循环给（第 8、9 集就是下排中/下排左时可用 START 指定起点）。
#   START=8 ./scripts/ab_arm.sh ours20a/29999 2   # 从第 8 个点位（下排中）开始
set -uo pipefail
cd "$(dirname "$0")/.."

CKPT="${1:?用法: ab_arm.sh <ckpt> <n> [--dry]}"
N="${2:-1}"
DRY=0; [ "${3:-}" = "--dry" ] && DRY=1
OBJ="${OBJ:-block}"
START="${START:-1}"
BLOCK_START=$(( (START - 1) % 9 ))

POS_NAME=("上排左" "上排中" "上排右" "中排左" "中排中" "中排右" "下排左" "下排中" "下排右")
POS_HINT=("u186 v125" "u343 v125" "u500 v125" "u186 v228" "u343 v228" "u500 v228" "u186 v332" "u343 v332" "u500 v332")
# EDGES=1：只跑难点列（左右两列各 3 行），中列省略——中列两臂都是 6/6，跑了浪费
if [ "${EDGES:-0}" != "0" ]; then
  POS_NAME=("上排左" "中排左" "下排左" "上排右" "中排右" "下排右")
  POS_HINT=("u110 v100" "u110 v210" "u95  v295" "u600 v100" "u610 v215" "u625 v350")
fi

log="data/validation/arm_$(echo "$CKPT" | tr '/' '_')_$(date +%Y%m%d_%H%M%S).log"
echo "臂 $CKPT   物体 $OBJ   本批 $N 集   日志 $log"

if [ "$DRY" = 1 ]; then
  echo "[dry] ./scripts/serve_ours4.sh $CKPT"
else
  ./scripts/serve_ours4.sh "$CKPT" 2>&1 | tail -6
  python3 scripts/health.py >/dev/null 2>&1 || { echo "!! 自检不过，先修隧道/机械臂"; exit 1; }
  # 整批期间挂自愈隧道
  pgrep -f "[t]unnel.sh --watch" >/dev/null || setsid nohup ./scripts/tunnel.sh --watch >/tmp/tunnel_watch.log 2>&1 < /dev/null &
fi

# Ctrl-C 只跳过当前这一集，不退出批次（2026-12-03 用户要求）
SKIPPED=0; N_SKIP=0
trap 'SKIPPED=1; echo; echo "   （已中断本集，继续下一集；想整批退出按 q）"' INT

consec=0
for i in $(seq 1 "$N"); do
  idx=$(( (BLOCK_START + i - 1) % ${#POS_NAME[@]} ))
  if [ "$DRY" = 1 ]; then
    echo "[dry] 第 $i 集 → ${POS_NAME[$idx]}（${POS_HINT[$idx]}）"
    continue
  fi
  read -r -p "第 $i/$N 集：把物体摆到【${POS_NAME[$idx]}】（${POS_HINT[$idx]}），回车开始，q 退出 > " a
  [ "${a:-}" = "q" ] && { echo "操作员中止（已跑 $((i - 1))/$N）"; break; }
  { echo "===== 第 $i 集（${POS_NAME[$idx]}）====="; } >> "$log"
  SKIPPED=0
  DEPTH_SLOT=depth FIX=none FORWARD_FIX="${FORWARD_FIX:-}" FORWARD_FIX_MAX="${FORWARD_FIX_MAX:-}" ./scripts/validate_round.sh "$OBJ" 1 2>&1 | tee -a "$log"
  if [ "$SKIPPED" = 1 ]; then
    N_SKIP=$((N_SKIP + 1))
    echo "   第 $i 集记为跳过（不计成功也不计失败）；先把它放到一边，继续下一个位置"
    continue
  fi
  if tail -25 "$log" | grep -qE "^  #[0-9]+  FAIL"; then
    consec=$((consec + 1))
    # 默认不停跑（2026-12-03 用户要求：停下来还得重跑剩下的，更浪费）
    # 要旧行为就 STOP_AFTER_FAIL=2 ./scripts/ab_arm.sh ...
    if [ "${STOP_AFTER_FAIL:-0}" != "0" ] && [ "$consec" -ge "${STOP_AFTER_FAIL}" ]; then
      echo "!! 连续 $consec 集失败，按 STOP_AFTER_FAIL=$STOP_AFTER_FAIL 停（已跑 $i/$N）。看 $log"
      break
    fi
    [ "$consec" -ge 2 ] && echo "   （已连续 $consec 集失败，仍继续；想停用 STOP_AFTER_FAIL=2）"
  else
    consec=0
  fi
done

[ "$DRY" = 1 ] && { echo "[dry] 结束，未动机械臂"; exit 0; }
echo
echo "== 本臂汇总（$CKPT）"
ok=$(grep -cE "^  #[0-9]+  OK" "$log" 2>/dev/null || true)
fail=$(grep -cE "^  #[0-9]+  FAIL" "$log" 2>/dev/null || true)
echo "  $ok/$((ok + fail)) 成功（计划 $N，跳过 $N_SKIP）"
grep -E "^  #[0-9]+  (OK|FAIL)" "$log" 2>/dev/null | sed 's/^/  /'
echo "成功集可推评测集：python3 scripts/promote_run.py --run data/real_runs/v2_<时间戳>"
