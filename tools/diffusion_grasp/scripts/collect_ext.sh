#!/usr/bin/env bash
# Collect third-person-view episodes: wrist + D435i per step, DAgger recording on.
#
#   ./scripts/collect_ext.sh                       # little orange, 10 episodes
#   ./scripts/collect_ext.sh little_orange_45mm 5
#   ./scripts/collect_ext.sh red_block_30mm 5
#
# Before the first episode it checks the camera and the framing, and after the batch it
# reports how many steps actually got an external frame.
set -uo pipefail
cd "$(dirname "$0")/.."

obj="${1:-little_orange_45mm}"
n="${2:-10}"

extra=()
while IFS= read -r line; do
  [ -n "$line" ] && extra+=("$line")
done < <(python3 - "$obj" <<'PY'
import json, sys
from pathlib import Path
obj = sys.argv[1]
p = json.loads(Path('data/object_profiles.json').read_text()).get(obj)
if not p:
    sys.exit(f'no profile for {obj}')
print(f'--close-id5-offset={p.get("close_id5_offset", 0)}')
print(f'--servo-color={p.get("color", "orange")}')
print(f'--servo-min-area={p.get("min_area", 300)}')
for flag, key in (('--servo-u', 'servo_u'), ('--servo-v', 'servo_v'),
                  ('--empty-id1', 'empty_id1'), ('--max-id1', 'max_id1')):
    if p.get(key) is not None:
        print(f'{flag}={p[key]}')
PY
)

echo "== 舵机静止自检（不动机械臂）"
python3 scripts/servo_quiet_check.py --rest-only || {
  echo "!! 有轴在抖，先查再采集"; read -r -p "仍然继续？y/n > " a; [ "${a:-}" = "y" ] || exit 1
}

echo "== 外部相机自检"
cam_color=$(python3 -c "import json,sys;p=json.load(open('data/object_profiles.json')).get(sys.argv[1]) or {};print(p.get('color','orange'))" "$obj")
if ! ROS_DOMAIN_ID=100 python3 scripts/ext_cam.py --probe --color "$cam_color"; then
  echo "!! D435i 没出图：先跑 bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh"
  read -r -p "仍然继续采集（只存腕部视角）？y/n > " a
  [ "${a:-}" = "y" ] || exit 1
fi

# Collection records what the POLICY does plus what the HUMAN corrects. The automatic
# close-fix / path-fix / servo are inference-time helpers: they add 5-8 scripted snapshots
# per episode and teach the model the script's moves instead of the operator's
# (2026-11-14: "去掉校正,反而拖慢了采集"). Safety stays on: a pose-based tool-height floor.
for i in $(seq 1 "$n"); do
  echo
  echo "=============== $obj $i/$n ==============="
  # Which areas still need episodes - visible while collecting, not in a separate terminal
  python3 scripts/coverage_report.py --object "$obj" --quiet \
      ${NEED_V:+--need-v "$NEED_V" --need-n "$n"}
  if [ "$i" -gt 1 ]; then
    echo "摆好物体（换位置 / 换物体），相机不动。q 退出 > "
    read -r ans
    [ "${ans:-}" = "q" ] && break
  fi
  python3 scripts/run_v2.py --policy remote --steps 45 --skip-detect \
      --object "$obj" --dagger --save-ext --ext-policy auto \
      --guards minimal --no-place-back --release-lift-mm 0 "${extra[@]}" || break
done

echo
echo "== 外部图覆盖检查"
python3 scripts/check_ext_coverage.py --since "$(date +%Y%m%d)"
