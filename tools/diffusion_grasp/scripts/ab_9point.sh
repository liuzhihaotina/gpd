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
  local tag="$1" ckpt="$2" log="$3" i
  echo "===== 臂 $tag（$ckpt）=====" | tee -a "$log"
  if [ "$DRY" = 1 ]; then
    echo "[dry] ./scripts/serve_ours4.sh $ckpt"
  else
    ./scripts/serve_ours4.sh "$ckpt" 2>&1 | tee -a "$log" | tail -3
    python3 scripts/health.py >/dev/null 2>&1 || { echo "!! 自检不过，停在这里看 $log"; return 1; }
  fi
  for i in $(seq 1 "$N"); do
    local idx=$(( (i - 1) % 9 ))
    ask "第 $i/$N 集：把红木块摆到【${POS_NAME[$idx]}】（${POS_HINT[$idx]}），回车开始，q 退出 > " || return 0
    if [ "$DRY" = 1 ]; then
      echo "[dry] DEPTH_SLOT=depth FIX=none ./scripts/validate_round.sh block 1"
      continue
    fi
    DEPTH_SLOT=depth FIX=none ./scripts/validate_round.sh block 1 2>&1 | tee -a "$log"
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

run_arm "$ARM_A" "$ARM_A" "$LOGA" || exit 1
run_arm "$ARM_B" "$ARM_B" "$LOGB" || exit 1
[ "$DRY" = 1 ] && { echo "[dry] 结束，未动机械臂"; exit 0; }

# ---------- 对照表 ----------
{
  echo "A/B 真机对照  $(date '+%F %H:%M')"
  echo "臂 A $ARM_A   臂 B $ARM_B   每臂 $N 集   两臂 DEPTH_SLOT=depth"
  echo
  printf "%-22s %-6s %-6s %-8s %-8s\n" "臂" "结果" "闭爪" "指尖z" "步数"
  for pair in "A $LOGA" "B $LOGB"; do
    set -- $pair
    tag=$1; log=$2
    ok=$(grep -cE "^  #[0-9]+  OK" "$log" 2>/dev/null || echo 0)
    fail=$(grep -cE "^  #[0-9]+  FAIL" "$log" 2>/dev/null || echo 0)
    printf "%-22s %s/%s\n" "$tag" "$ok" "$((ok + fail))"
    grep -E "^  #[0-9]+  (OK|FAIL)" "$log" 2>/dev/null | sed 's/^/    /'
  done
  echo
  echo "每臂明细日志：$LOGA / $LOGB"
} | tee "$SUM"

echo
echo "汇总写入 $SUM"
echo "下一步：python3 scripts/promote_run.py --run data/real_runs/v2_<成功那集>   # 成功集推入评测集"
