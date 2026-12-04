#!/usr/bin/env bash
# Run one validation batch and log everything to data/validation/.
#
#   ./scripts/validate_round.sh block 3      # 红木块 30mm（别名 block）
#   ./scripts/validate_round.sh bigblock 3   # 大木块 40mm（别名 bigblock / wblock）
#   ./scripts/validate_round.sh orange 3     # 小橘子（别名 orange）
#   ./scripts/validate_round.sh yellow_eraser_20mm 3     # any key from data/object_profiles.json
#   BLEND=0 ./scripts/validate_round.sh red_block_30mm 6 # turn the ensembling off (A/B)
#   DEPTH_SLOT=depth ./scripts/validate_round.sh block 3  # 深度模型：第三槽喂 D435i 深度编码图
#   默认 BLEND=4：A/B 里 4/6 → 6/6、步数 7.7 → 7.0（6 集，方向明确）
#
# Per-object knobs (colour preset, close height offset, expected size) come from
# data/object_profiles.json; the policy, the servo and the safety guards are shared.
set -uo pipefail
cd "$(dirname "$0")/.."

mode="${1:-}"
n="${2:-5}"
# 别名只做“打字方便”，不再把位置词（right/middle）映射成物体：
# 之前 right/middle 都指小橘子，验大木块时有人写 block 结果标签全错（2026-11-27）
case "$mode" in
  block)            obj=red_block_30mm ;;      # 30 mm 红方块
  bigblock|wblock)  obj=wooden_block_40mm ;;   # 40 mm 大木块
  cuboid)           obj=blue_cuboid_30mm ;;
  orange)           obj=little_orange_45mm ;;
  "")               echo "用法: ./scripts/validate_round.sh <物体名|别名> [集数]";                     echo "别名: block=红木块 bigblock=大木块 cuboid=蓝长方体 orange=小橘子"; exit 2 ;;
  *)                obj="$mode" ;;
esac

extra=()
while IFS= read -r line; do
  [ -n "$line" ] && extra+=("$line")
done < <(python3 - "$obj" <<'PY'
import json, sys
from pathlib import Path
obj = sys.argv[1]
prof = json.loads(Path('data/object_profiles.json').read_text())
p = prof.get(obj)
if not p:
    sys.exit(f'no profile for {obj} in data/object_profiles.json')
print(f'--close-id5-offset={p.get("close_id5_offset", 0)}')
print(f'--servo-color={p.get("color", "orange")}')
print(f'--servo-min-area={p.get("min_area", 300)}')
for flag, key in (('--servo-u', 'servo_u'), ('--servo-v', 'servo_v'),
                  ('--empty-id1', 'empty_id1'), ('--max-id1', 'max_id1')):
    if p.get(key) is not None:
        print(f'{flag}={p[key]}')
if p.get('hsv'):
    print(f'--servo-hsv={p["hsv"]}')
print('--skip-detect')      # detection runs host-side (largest colour blob)
PY
)

mkdir -p data/validation
log="data/validation/${mode}_$(date +%Y%m%d_%H%M%S).log"
[ -f data/served_model.txt ] && echo "== 当前服务模型：$(cut -f1,2 data/served_model.txt | tr '\t' ' ')"
echo "== 批次 $mode：$n 集  object=$obj  extra=${extra[*]:-none}  log=$log"
if ! python3 scripts/health.py; then
  echo "   健康检查不过，自动重开隧道再试一次（2026-12-01：摆物体时的网络抖动会把隧道掐掉）"
  ./scripts/tunnel.sh >/dev/null 2>&1
  sleep 3
  python3 scripts/health.py || { echo "通道不通，先修好再跑"; exit 1; }
fi

# cam_high is the D435i view in training, so every evaluation episode must have it.
# Without the driver the whole batch would run on a black slot and the numbers would not be
# comparable with any other round (2026-11-19).
cam_color=$(python3 -c "import json,sys;p=json.load(open('data/object_profiles.json')).get(sys.argv[1]) or {};print(p.get('color','orange'))" "$obj")
echo "== 外部相机自检（cam_high = D435i）"
if ! ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-100}" python3 scripts/ext_cam.py --probe --color "$cam_color"; then
  echo "!! D435i 没出图：先跑 bash /ws/docs/真机/tmp/commands/start_d435i_domain100.sh"
  read -r -p "继续（整批 cam_high 会是黑槽，成绩不可与其他批比较）？y/n > " a
  [ "${a:-}" = "y" ] || exit 1
fi

for i in $(seq 1 "$n"); do
  echo "=============== $mode $i/$n ===============" | tee -a "$log"
  # ours4 was trained with cam_high = D435i third-person view: feed it at inference too
  # (auto = use the camera when it is up, black slot otherwise, which the policy masks out)
  # Pure policy: no pre-close joint correction, no pixel servo. Both were measured to hurt
  # (the servo pulled the tool into the table and drove v 94 px away on 2026-11-16 04:52).
  # WITH_FIX=1 restores them for A/B.
  # CHUNK=2 is right for THIS model: its plan[0] is a "settle" step (Δ4 ~-17) and plan[1]
  # carries the whole move (Δ4 -257). Executing only step 0 every time = the arm crawls at
  # 2-8 pulses/step. CHUNK=2 executes the move, still clamped by CAP/id5-step.
  # FIX=all    : correction + servo      (old default)
  # FIX=close  : correction only         (use this while the model's depth is short)
  # FIX=none   : pure policy             (default)
  case "${FIX:-none}" in
    all)   fix_flags=() ;;
    close) fix_flags=(--no-path-fix --no-servo) ;;
    *)     fix_flags=(--no-close-fix --no-path-fix --no-servo) ;;
  esac
  python3 scripts/run_v2.py --policy remote --steps 60 --object "$obj" \
      --ext-policy auto --save-ext --z-min-mm 10 --chunk "${CHUNK:-2}" \
      --depth-slot "${DEPTH_SLOT:-wrist}" \
      --blend "${BLEND:-4}" --blend-tau "${BLEND_TAU:-1.0}" \
      $( [ "${TIP_LOG:-1}" = "1" ] && echo --tip-height-log ) "${fix_flags[@]}" \
      $( [ -n "${FORWARD_FIX:-}" ] && echo --forward-fix "$FORWARD_FIX" ) \
      $( [ -n "${FORWARD_FIX_MAX:-}" ] && echo --forward-fix-max "$FORWARD_FIX_MAX" ) \
      "${extra[@]}" 2>&1 | tee -a "$log"
  code=${PIPESTATUS[0]}
  if [ "$code" -ne 0 ]; then
    echo "!! 第 $i 集异常退出（code $code），停下来看看 $log" | tee -a "$log"
    break
  fi
done

echo
echo "== 本批汇总"
python3 - "$log" <<'PY'
import ast, sys
ok = total = 0
for line in open(sys.argv[1], errors='replace'):
    if not line.startswith('结果 '):
        continue
    total += 1
    try:
        r = ast.literal_eval(line[3:].strip())
    except (ValueError, SyntaxError):
        continue
    s = r.get('servo') or {}
    print(f"  #{total}  {'OK  ' if r.get('success') else 'FAIL'}  ID1 {r.get('id1_after_close')}  "
          f"lift {r.get('id1_grew_after_lift')}  servo {s.get('err')}")
    ok += bool(r.get('success'))
print(f"  {ok}/{total} success")
PY
