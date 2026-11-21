#!/usr/bin/env bash
# Run the fixed 9-point evaluation grid: 1 episode per point, in a fixed order.
#
#   ./scripts/eval_9points.sh red_block_30mm
#   ./scripts/eval_9points.sh red_block_30mm --repeat 2      # 18 episodes
#
# Each point is a (u, v) target from eval_protocol.md. The script prints the target, waits for
# the operator to place the object (measured with where_am_i.py), then runs exactly one episode.
# Keeping the order and the targets fixed is what makes rounds comparable: the same checkpoint
# re-run differs by ~2 of 10 episodes, so a 3-episode batch cannot resolve a 20 pp change.
set -uo pipefail
cd "$(dirname "$0")/.."

obj="${1:?用法: $0 <object> [--repeat N]}"
repeat=1
[ "${2:-}" = "--repeat" ] && repeat="${3:-2}"

# grid centres from data/calib_reach/law.json (u_range 106-580, v_range 74-383)
points=( "185,125" "343,125" "501,125" "185,228" "343,228" "501,228" "185,332" "343,332" "501,332" )

echo "== 9 点评测：$obj，每点 $repeat 集，共 $(( ${#points[@]} * repeat )) 集"
echo "== 先把物体摆到目标点：另开一个终端跑"
echo "   python3 scripts/where_am_i.py --object $obj --target <点>"

for r in $(seq 1 "$repeat"); do
  for pt in "${points[@]}"; do
    u="${pt%,*}"; v="${pt#*,}"
    echo
    echo "=================================================="
    echo "  第 $r 轮  目标 u=$u v=$v"
    echo "=================================================="
    python3 scripts/where_am_i.py --object "$obj" --target "$pt" || {
      echo "!! 摆位检查失败，跳过这个点"; continue; }
    read -r -p "摆好后回车=跑这一集，s=跳过，q=结束 > " a
    [ "${a:-}" = "q" ] && exit 0
    [ "${a:-}" = "s" ] && continue
    FIX=none ./scripts/validate_round.sh "$obj" 1 || true
  done
done

echo
echo "== 汇总"
python3 scripts/eval_round_report.py --object "$obj" --last $(( ${#points[@]} * repeat )) --write
