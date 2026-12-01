#!/usr/bin/env bash
# 真机 A/B：两版模型各跑同一批 9 个点位，一条命令跑完，最后出对照表。
#
#   ./scripts/ab_9point.sh                                   # ours20a vs ours20b，各 9 集
#   ./scripts/ab_9point.sh ours20a/29999 ours6/24999 3       # 自定义两臂与集数
#   ./scripts/ab_9point.sh --dry                             # 只打印计划，不动机械臂
#
# 设计要点
#   · 两臂都用 DEPTH_SLOT=depth：ours20a/20b 训练时第 3 槽是深度图（混合），
#     推理时也必须喂深度，否则分布不一致
#   · 每个点位跑 1 集，跑完暂停等你换位置；位置顺序固定（上→中→下，左→中→右）
#   · 每臂日志 data/validation/ab_<tag>_<时间>.log，结束时打印逐点对照
set -uo pipefail
cd "$(dirname "$0")/.."

DRY=0
if [ "${1:-}" = "--dry" ]; then DRY=1; shift; fi
ARM_A="${1:-ours20a/29999}"
ARM_B="${2:-ours20b/29999}"
N="${3:-9}"

POS_NAME=("上排左" "上排中" "上排右" "中排左" "中排中" "中排右" "下排左" "下排中" "下排右")
POS_HINT=("u186 v125" "u343 v125" "u500 v125" "u186 v228" "u343 v228" "u500 v228" "u186 v332" "u343 v332" "u500 v332")

stamp=$(date +%Y%m%d_%H%M%S)
LOGA="data/validation/ab_$(echo "$ARM_A" | tr '/' '_')_${stamp}.log"
LOGB="data/validation/ab_$(echo "$ARM_B" | tr '/' '_')_${stamp}.log"
SUM="data/validation/ab_summary_${stamp}.txt"

ask() {  # 返回 0 继续，1 退出
  local msg="$1" ans
  [ "$DRY" = 1 ] && { echo "[dry] $msg"; return 0; }
  read -r -p "$msg" ans
  [ "${ans:-}" = "q" ] && return 1
  return 0
}

run_arm() {  # $1=tag $2=ckpt $3=log
  local tag="$1" ckpt="$2" log="$3" i consec=0
  echo "===== 臂 $tag（$ckpt）=====" | tee -a "$log"
  if [ "$DRY" = 1 ]; then
    echo "[dry] ./scripts/serve_ours4.sh $ckpt"
  else
    ./scripts/serve_ours4.sh "$ckpt" 2>&1 | tee -a "$log" | tail -3
    python3 scripts/health.py >/dev/null 2>&1 || { echo "!! 自检不过，停在这里看 $log"; return 1; }
  fi
  for i in $(seq 1 "$N"); do
    local idx=$(( (i - 1) % 9 ))
    ask "第 $i/$N 集：把红木块摆到【${POS_NAME[$idx]}】（${POS_HINT[$idx]}），回车开始，q 退出 > " || { echo "!! 操作员中止（本臂已跑 $((i-1))/$N 集）"; return 2; }
    if [ "$DRY" = 1 ]; then
      echo "[dry] DEPTH_SLOT=depth FIX=none ./scripts/validate_round.sh block 1"
      continue
    fi
    DEPTH_SLOT=depth FIX=none ./scripts/validate_round.sh block 1 2>&1 | tee -a "$log"
    # validate_round 异常时 break 后正常退出（退出码 0），又经过 tee，拿不到失败。
    # 只能从它末尾的 "  #N  FAIL" 行判断；连续两集失败就停，别刷满 9 次
    if tail -25 "$log" | grep -qE "^  #[0-9]+  FAIL"; then
      consec=$((consec + 1))
      [ "$consec" -ge 2 ] && { echo "!! 连续 2 集失败，停这一臂（看 $log）"; return 1; }
    else
      consec=0
    fi
  done
}

if [ "$DRY" = 1 ]; then
  echo "== A/B 计划 =="
  echo "臂 A: $ARM_A   臂 B: $ARM_B   每臂 $N 集   两臂都 DEPTH_SLOT=depth"
  for i in $(seq 1 "$N"); do
    idx=$(( (i - 1) % 9 ))
    echo "  第 $i 集 → ${POS_NAME[$idx]}（${POS_HINT[$idx]}）"
  done
fi

rc=0
run_arm "$ARM_A" "$ARM_A" "$LOGA" || rc=$?
if [ "$rc" = 0 ]; then run_arm "$ARM_B" "$ARM_B" "$LOGB" || rc=$?; fi
[ "$rc" = 0 ] || echo "!! 本轮提前结束（rc=$rc），已跑完的集照样进汇总"
[ "$DRY" = 1 ] && { echo "[dry] 结束，未动机械臂"; exit 0; }

# ---------- 对照表 ----------
{
  echo "A/B 真机对照  $(date '+%F %H:%M')"
  echo "臂 A $ARM_A   臂 B $ARM_B   每臂计划 $N 集   两臂 DEPTH_SLOT=depth"
  echo
  printf "%-22s %-6s %-6s %-8s %-8s\n" "臂" "结果" "闭爪" "指尖z" "步数"
  for pair in "A $LOGA" "B $LOGB"; do
    set -- $pair
    tag=$1; log=$2
    # grep -c 无匹配时自己就打印 0 并返回 1；写成 "|| echo 0" 会得到 "0<换行>0"，
    # 后面 $((ok+fail)) 直接 syntax error（2026-12-01 实测）
    ok=$(grep -cE "^  #[0-9]+  OK" "$log" 2>/dev/null || true)
    fail=$(grep -cE "^  #[0-9]+  FAIL" "$log" 2>/dev/null || true)
    ran=$((ok + fail))
    flag=""
    [ "$ran" -lt "$N" ] && flag="   ← 只跑了 $ran/$N 集，不算满分"
    printf "%-22s %s/%s（计划 %s）%s\n" "$tag" "$ok" "$ran" "$N" "$flag"
    grep -E "^  #[0-9]+  (OK|FAIL)" "$log" 2>/dev/null | sed 's/^/    /'
  done
  echo
  echo "每臂明细日志：$LOGA / $LOGB"
} | tee "$SUM"

echo
echo "汇总写入 $SUM"
echo "下一步：python3 scripts/promote_run.py --run data/real_runs/v2_<成功那集>   # 成功集推入评测集"
