#!/usr/bin/env bash
# 21_collect_task.sh — 按任务采集（人工，机器人在场；每集回车放行）
#
# 用法:
#   bash src/command/21_collect_task.sh place_side red_block_30mm green_block_30mm 10
#   bash src/command/21_collect_task.sh place_in   red_block_30mm small_box        10
#   bash src/command/21_collect_task.sh push_side  red_block_30mm -                10
#   bash src/command/21_collect_task.sh stack      red_block_30mm green_block_30mm 10
#   bash src/command/21_collect_task.sh handover_static red_block_30mm -           10
#
#  参数: <task> <A物体名> <B参照物|-> <集数>
#  产物: diffusion_grasp/data/collect/<date>/{episodes,rejected}/<stamp>
#  同时把 task 元数据写进 batch 清单，供 22_build_task_dataset.sh 使用
set -uo pipefail
SELF_DIR="$(cd "$(dirname "$0")" && pwd)"   # 先固化绝对路径：后面会 cd 到 diffusion_grasp
DG=/home/dir/ws/tools/diffusion_grasp
TASK="${1:?用法: 21_collect_task.sh <task> <A> <B|-> <n>}"
A="${2:?缺 A 物体名}"
B="${3:--}"
N="${4:-10}"
cd "$DG" || exit 1

case "$TASK" in
  place_side|place_in|push_side|stack|handover_static) ;;
  *) echo "!! task 必须是 place_side|place_in|push_side|stack|handover_static"; exit 2 ;;
esac

# 检测器默认关闭：cloud 检测要连云端、local 要 ~9 s/帧，都不适合交互采集。
# 关掉只影响 u/v/w 特征（事后可用 scripts/backfill_uv.py 补），帧+位形+动作全部照常记录。
PROMPT_ARG=()
[ "${DETECT:-0}" = "1" ] && PROMPT_ARG=(--prompt "the $A" --detector "${DETECTOR:-cloud}")

# 前置：机械臂/ROS/相机/HOME 一条命令搞定（SKIP_PREFLIGHT=1 可跳过）
if [ "${SKIP_PREFLIGHT:-0}" != "1" ]; then
  bash "$SELF_DIR/23_collect_preflight.sh" ${PREFLIGHT_ARGS:-} || {
    echo "!! 前置未通过，已中止（修好后重跑本命令即可）"; exit 1; }
  echo
fi

MAP_DIR=/home/dir/ws/tools/general_vla/data/task_batches
mkdir -p "$MAP_DIR"
STAMP=$(date +%Y%m%d_%H%M%S)
MAP="$MAP_DIR/${TASK}_${STAMP}.json"
python3 - "$MAP" "$TASK" "$A" "$B" <<'PY'
import json, sys, pathlib
mapf, task, A, B = sys.argv[1:5]
import time
pathlib.Path(mapf).write_text(json.dumps({
    'task': task, 'A': A, 'B': None if B == '-' else B, 'stamp': pathlib.Path(mapf).stem,
    'started_at': time.time(),
    'note': '采集后用 22_build_task_dataset.sh 补齐 episode_id → task 映射并标注'}, ensure_ascii=False, indent=1))
print('batch meta:', mapf)
PY

echo "== 任务 $TASK：A=$A B=$B 目标 $N 集"
echo "   提示：T1/T2/T4 每集要把 A 放到 B 附近/容器/顶面；T3 不闭爪直接推；T5 由人手静止持物"
echo "   HOME 后按回车采集；单集内用 z/x 微调、c 闭爪、o 张爪、l 抬起、y/n 判定"
case "$TASK" in
  place_side) HINT="抓 A → 抬 → 横移到 B 左侧约 50 mm → 降到桌面 → 张爪（o）→ 抬离" ;;
  place_in)   HINT="抓 A → 抬 → 移到容器口上方 → 降到口沿+10 mm 左右 → 张爪（o）→ 抬离" ;;
  push_side)  HINT="不闭爪 → 降到物体侧面（略低于顶面）→ 横向推到目标线 → 抬离" ;;
  stack)      HINT="抓 A → 抬到 B 顶面+15 mm → 缓降 → 张爪（o）→ 抬离" ;;
  handover_static) HINT="人手静止持物 → 从上方抓（空中）→ 抬 → 移到桌面 → 张爪" ;;
esac
echo "   本任务动作要点：$HINT"
read -r -p "准备好按回车开始（q 退出）> " go
[ "${go:-}" = "q" ] && exit 0

python3 scripts/collect_manual.py --object "$A" --n "$N" --save-ext "${PROMPT_ARG[@]}"
echo
echo "== 本批结束。刚采的集在 data/collect/$(date +%Y%m%d)/episodes*"
echo "   下一步：bash src/command/22_build_task_dataset.sh $MAP"
