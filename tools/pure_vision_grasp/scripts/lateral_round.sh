#!/bin/bash
# 横向覆盖采集：一集一集采，自动记录每集开头的 u（木块横向像素）。
#
#   bash scripts/lateral_round.sh            # 采一集
#   bash scripts/lateral_round.sh 14         # 每集最多 14 步
#
# 设计要点
#   * 不需要手写动作序列：采用模型建议，你随时用绝对值纠正（例如 6=505）
#   * **闭合只能你敲 c**，脚本不会替你闭合
#   * 每集开头先读一次 u，若与已有集的 u 相差 < 8 px 就提醒你换个位置再采，
#     否则同样的画面配同样的动作，采 15 集也只等于 1 集
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT="$HERE/.."
STEPS="${1:-14}"
OUT="$ROOT/data/抓取红木块序列集合/位置3/采集_20261030_横向"
MODEL="${MODEL:-$ROOT/data/bc_v13/model.pt}"   # v13 = 加入 ID2 后的模型
mkdir -p "$OUT"

read -r U W AXES < <(cd "$ROOT" && timeout 180 python3 - <<'PY'
import sys
sys.path.insert(0, 'scripts')
from step_client import StepChannel
with StepChannel() as ch:
    f = ch.call({'cmd': 'features'})
    s = ch.call({'cmd': 'state'})
axes = s.get('axes') or {}
print(f.get('u'), f.get('w'), ' '.join(f'{k}={axes.get(k)}' for k in ('1', '3', '4', '5', '6')))
PY
)

if [ "$U" = "None" ] || [ -z "$U" ]; then
  echo "!! 画面里看不到木块（u=None）。先把木块摆到相机视野内，或让机械臂回 home"
  echo "   当前位形: $AXES"
  exit 2
fi

echo "本集起点：u=$U  w=$W   位形 $AXES"
cd "$ROOT" && python3 - "$OUT" "$U" "$W" <<'PY'
import json, statistics, sys
from pathlib import Path
out, u, w = Path(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3] or 0)
seen = []
for label in out.glob('dagger_*/label.json'):
    info = json.loads(label.read_text())
    if info.get('start_u') is not None:
        seen.append((info['start_u'], info.get('start_w')))
if not seen:
    print('  已有横向数据：无（这是第 1 集）')
    raise SystemExit
us = sorted(v for v, _ in seen)
print('  已有起点 u：' + '  '.join(f'{v:.0f}' for v in us))
near = [v for v in us if abs(v - u) < 15]
if near:
    print(f'  !! 与已有 {near[0]:.0f} 只差 {abs(near[0] - u):.0f} px —— 画面几乎一样，'
          f'训练价值很低。横向挪 2 cm（约 20–30 px）再采。')
else:
    print(f'  最近一集相差 {min(abs(v - u) for v in us):.0f} px ✓（合格线 15 px）')
    span = max(max(us), u) - min(min(us), u)
    print(f'  当前横向覆盖 {min(min(us), u):.0f}~{max(max(us), u):.0f}，跨度 {span:.0f} px')
ws = [x for _, x in seen if x]
if ws and w:
    mid = statistics.median(ws)
    shift = (w - mid) * -1.9          # 实测 ID5 = 460 - 1.9*(w-138)
    if abs(w - mid) > 18:
        print(f'  !! 深度偏得太多：本集 w={w:.0f}，已有中位 {mid:.0f}（相当于抓取位 ID5 差 {shift:+.0f} pulse）。'
              f'把木块往底座方向挪 1–2 cm 再采。')
    else:
        print(f'  深度 w={w:.0f} vs 中位 {mid:.0f}：可接受（约 ID5 {shift:+.0f} pulse，'
              f'你现场纠正深度即可，这反而让模型学到"深度也看图像"）')
PY

echo
echo "输入：回车=采纳策略   k=全不动   c=闭合   q=退出   例如 6=505 或 2=520（绝对值）"
echo "提示：木块偏一侧时两指可能不平行 → 用 2=xxx 转腕部让两指与木块对齐（安全区间 300–700，500=水平，±47°）"
exec python3 "$HERE/dagger_collect.py" --model "$MODEL" --out-root "$OUT" \
     --steps "$STEPS" --tag "u$(printf '%.0f' "$U")"
