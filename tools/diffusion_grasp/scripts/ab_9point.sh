#!/usr/bin/env bash
# 真机 A/B：两版模型在同样 9 个点位上交替跑，分块交错以摊平时间漂移。
#
#   ./scripts/ab_9point.sh                                  # ours20a vs ours20b，红木块，各 9 集
#   ./scripts/ab_9point.sh --object bigblock                # 换成大木块
#   ./scripts/ab_9point.sh ours20a/29999 ours6/24999 3      # 自定义两臂与集数
#   ./scripts/ab_9point.sh --dry                            # 只打印计划，不动机械臂
#   BLOCK=3 每个模型连续跑几集再换（默认 3；设 1 = 每集都换，最公平但最慢）
#
# 为什么分块交错
#   串行（A 全 9 集 → B 全 9 集）要等 30+ 分钟，中间桌面/光照/相机漂移会全算到 B 头上。
#   每 3 集换一次，漂移被平摊；代价是多切 4 次模型（约 10 分钟）。
#
# 已知坑（都已在代码里处理）
#   · grep -c 无匹配时会打印 0 且返回 1，"|| echo 0" 会拼出 "0\n0" → 用 || true
#   · validate_round.sh 异常时只 break、退出码仍是 0，再经过 tee 更拿不到 → 看末尾 FAIL 行
#   · q 只结束当前臂且汇总会把它当满分 → 中止整轮，汇总标注"只跑了 x/N"
set -uo pipefail
cd "$(dirname "$0")/.."

DRY=0
OBJ="block"
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --dry)    DRY=1; shift ;;
    --object) OBJ="${2:?--object 需要一个值}"; shift 2 ;;
    *)        ARGS+=("$1"); shift ;;
  esac
done
ARM_A="${ARGS[0]:-ours20a/29999}"
ARM_B="${ARGS[1]:-ours20b/29999}"
N="${ARGS[2]:-9}"
BLOCK="${BLOCK:-3}"

POS_NAME=("上排左" "上排中" "上排右" "中排左" "中排中" "中排右" "下排左" "下排中" "下排右")
POS_HINT=("u186 v125" "u343 v125" "u500 v125" "u186 v228" "u343 v228" "u500 v228" "u186 v332" "u343 v332" "u500 v332")

stamp=$(date +%Y%m%d_%H%M%S)
LOGA="data/validation/ab_$(echo "$ARM_A" | tr '/' '_')_${stamp}.log"
LOGB="data/validation/ab_$(echo "$ARM_B" | tr '/' '_')_${stamp}.log"
SUM="data/validation/ab_summary_${stamp}.txt"
SERVE=0            # 本轮当前已加载的臂（A/B），0=还没起服务

ask() { [ "$DRY" = 1 ] && { echo "[dry] $1"; return 0; }; local ans; read -r -p "$1" ans; [ "${ans:-}" = "q" ] && return 1; return 0; }

serving() {  # $1=臂标记 $2=ckpt
  [ "$SERVE" = "$1" ] && return 0
  if [ "$DRY" = 1 ]; then echo "[dry] ./scripts/serve_ours4.sh $2"; SERVE="$1"; return 0; fi
  echo "== 切服务到 $2"
  echo "   （切服务约 1-3 分钟，下面会实时输出）"
  ./scripts/serve_ours4.sh "$2" 2>&1
  python3 scripts/health.py >/dev/null 2>&1 || { echo "!! 自检不过（隧道/机械臂），停在这里"; return 1; }
  SERVE="$1"
}

run_one() {  # $1=臂标记 $2=ckpt $3=log $4=全局集号
  local arm="$1" ckpt="$2" log="$3" i="$4" idx=$(( ($4 - 1) % 9 ))
  serving "$arm" "$ckpt" || return 1
  ask "第 $i/$N 集（臂 $arm）：把物体摆到【${POS_NAME[$idx]}】（${POS_HINT[$idx]}），回车开始，q 退出 > " || return 2
  [ "$DRY" = 1 ] && { echo "[dry] DEPTH_SLOT=depth FIX=none ./scripts/validate_round.sh $OBJ 1"; return 0; }
  { echo "===== 臂 $arm 第 $i 集（${POS_NAME[$idx]}）====="; } >> "$log"
  DEPTH_SLOT=depth FIX=none ./scripts/validate_round.sh "$OBJ" 1 2>&1 | tee -a "$log"
  # validate_round 异常时退出码仍是 0，只能看它末尾打的 "  #N  FAIL"
  if tail -25 "$log" | grep -qE "^  #[0-9]+  FAIL"; then
    CONSEC=$((CONSEC + 1))
    [ "$CONSEC" -ge 2 ] && { echo "!! 连续 2 集失败，停（看 $log）"; return 1; }
  else
    CONSEC=0
  fi
  return 0
}

if [ "$DRY" = 1 ]; then
  echo "== A/B 计划 =="
  echo "物体 $OBJ   臂 A $ARM_A   臂 B $ARM_B   每臂 $N 集   分块 $BLOCK 集一换"
  echo "点位序列（两臂相同，逐集配对）："
  for i in $(seq 1 "$N"); do idx=$(( (i - 1) % 9 )); echo "  第 $i 集 → ${POS_NAME[$idx]}（${POS_HINT[$idx]}）"; done
fi

# 整轮期间挂一个自愈隧道：断线自动重开（摆物体/走神时的网络抖动）
if [ "$DRY" = 0 ] && ! pgrep -f "[t]unnel.sh --watch" >/dev/null; then
  setsid nohup ./scripts/tunnel.sh --watch >/tmp/tunnel_watch.log 2>&1 < /dev/null &
  echo "   已启动 tunnel --watch（断线自愈）"
fi

CONSEC=0
rc=0
i=0
while [ "$i" -lt "$N" ] && [ "$rc" -eq 0 ]; do
  blk_end=$(( i + BLOCK )); [ "$blk_end" -gt "$N" ] && blk_end="$N"
  for arm in A B; do
    case "$arm" in A) ckpt="$ARM_A"; log="$LOGA" ;; B) ckpt="$ARM_B"; log="$LOGB" ;; esac
    for j in $(seq $((i + 1)) "$blk_end"); do
      run_one "$arm" "$ckpt" "$log" "$j" || { rc=$?; break 2; }
    done
  done
  i="$blk_end"
  echo "---- 已完成 $i/$N 集（每臂各 $i 集）----"
done

[ "$DRY" = 1 ] && { echo "[dry] 结束，未动机械臂"; exit 0; }
[ "$rc" = 0 ] || echo "!! 本轮提前结束（rc=$rc），已跑完的集照样进汇总"

# ---------- 汇总 ----------
{
  echo "A/B 真机对照  $(date '+%F %H:%M')   物体 $OBJ"
  echo "臂 A $ARM_A   臂 B $ARM_B   每臂计划 $N 集   分块 $BLOCK   两臂 DEPTH_SLOT=depth"
  echo
  for pair in "A $LOGA" "B $LOGB"; do
    set -- $pair; tag=$1; log=$2
    ok=$(grep -cE "^  #[0-9]+  OK" "$log" 2>/dev/null || true)
    fail=$(grep -cE "^  #[0-9]+  FAIL" "$log" 2>/dev/null || true)
    ran=$((ok + fail)); flag=""
    [ "$ran" -lt "$N" ] && flag="   ← 只跑了 $ran/$N 集，不算满分"
    printf "臂 %s  %s/%s（计划 %s）%s\n" "$tag" "$ok" "$ran" "$N" "$flag"
    grep -E "^  #[0-9]+  (OK|FAIL)" "$log" 2>/dev/null | sed 's/^/    /'
    echo
  done
  echo "明细日志：$LOGA / $LOGB"
} | tee "$SUM"

echo
echo "汇总写入 $SUM"
echo "成功集可推入评测集：python3 scripts/promote_run.py --run data/real_runs/v2_<时间戳>"
