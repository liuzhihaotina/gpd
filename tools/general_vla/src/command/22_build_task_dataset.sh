#!/usr/bin/env bash
# 22_build_task_dataset.sh — 把刚采的一批任务集并入训练集 → 标注阶段/目标位 → 验收门 → （可选）导出 LeRobot
#
# 用法:
#   bash src/command/22_build_task_dataset.sh /home/dir/ws/tools/general_vla/data/task_batches/place_side_20261213_101500.json
#   bash src/command/22_build_task_dataset.sh <map.json> --lerobot      # 顺便导出 LeRobot（含每集自己的任务串）
#
# 步骤: build_dataset.py(collect→data/episodes) → 生成 task_map → annotate --write --check
#       → [--lerobot] to_lerobot.py + relabel_tasks.py
set -uo pipefail
DG=/home/dir/ws/tools/diffusion_grasp
GV=/home/dir/ws/tools/general_vla
MAP_IN="${1:?用法: 22_build_task_dataset.sh <batch_map.json> [--lerobot]}"
# 相对路径先变绝对：后面会 cd 到 diffusion_grasp，相对路径会失效
case "$MAP_IN" in
  /*) MAP="$MAP_IN" ;;
  *)  MAP="$(cd "$(dirname "$MAP_IN")" && pwd)/$(basename "$MAP_IN")" ;;
esac
[ -f "$MAP" ] || { echo "!! 找不到批次元数据：$MAP"; exit 1; }
LEROBOT=0
[ "${2:-}" = "--lerobot" ] && LEROBOT=1
mkdir -p "$GV/data"

echo "== 1/4 合并 collect → data/episodes"
cd "$DG" || exit 1
python3 scripts/build_dataset.py || { echo "!! build_dataset 失败"; exit 1; }

echo "== 2/4 生成本批 task_map"
python3 - "$MAP" "$GV/data/task_map.json" "$DG" <<'PY'
import json, sys, time
from pathlib import Path
batch = json.loads(Path(sys.argv[1]).read_text())
out = Path(sys.argv[2]); dg = Path(sys.argv[3])
started = batch.get('started_at') or 0
task, A, B = batch['task'], batch['A'], None if batch.get('B') in (None, '-') else batch['B']

# 本批采的集：collect/<date>/episodes/<stamp> 目录 mtime >= started
stamps = set()
for date in (dg / 'data/collect').glob('*'):
    for bucket in ('episodes', 'rejected'):
        for d in (date / bucket).glob('*'):
            if d.is_dir() and d.stat().st_mtime >= started - 5:
                stamps.add(d.name)
if not stamps:
    sys.exit('!! 本批没有新集：episodes/rejected 里都没有（pending/ 的半截集不算，'
             'started_at 对不上也走这里）')

# data/episodes 的 id = <stamp>_<source>
eps = [p for p in (dg / 'data/episodes').iterdir()
       if p.is_dir() and any(p.name.startswith(s + '_') for s in stamps)]
print(f'本批集数 {len(stamps)}，已并入训练集 {len(eps)}')
tm = {p.name: {'task': task, 'object_name': A, 'target_object': B,
               'b_at': batch.get('b_at'),
               'relation': {'place_side': 'left', 'place_in': 'in', 'push_side': 'push_left',
                            'stack': 'on', 'handover_static': 'from_hand'}[task]}
      for p in eps}
# 合并旧 task_map（累计）：只留 data/episodes 里还存在的集 + 本批新集
merged = {}
if out.exists():
    try:
        old = json.loads(out.read_text())
    except Exception:
        old = {}
    for k, v in old.items():
        if (dg / 'data/episodes' / k).is_dir():
            merged[k] = v
merged.update(tm)
print(f'累计 task_map：{len(merged)} 集（本批新增 {len(tm)}）')
out.write_text(json.dumps(merged, indent=1, ensure_ascii=False))
print('task_map:', out)
PY
[ -s "$GV/data/task_map.json" ] || { echo "!! task_map 为空"; exit 1; }

echo "== 3/4 标注（阶段 + 目标位）与验收门"
python3 "$GV/src/annotate_task_episodes.py" \
  --data "$DG/data/episodes" --task-map "$GV/data/task_map.json" --write --check \
  --ann-dir "$GV/data/annotations" | tail -25

if [ "$LEROBOT" = 1 ]; then
  echo "== 4/4 导出 LeRobot + 每集任务串"
  OUT="$GV/data/lerobot_tasks"
  rm -rf "$OUT"
  python3 "$DG/scripts/to_lerobot.py" --data "$DG/data/episodes" --out "$OUT" \
    --ids-file "$GV/data/task_ok_ids.txt" \
    --state-dim 7 --fps 30 || { echo "!! to_lerobot 失败"; exit 1; }
  python3 "$GV/src/relabel_tasks.py" --dataset "$OUT" --episodes "$DG/data/episodes" \
    --ann-dir "$GV/data/annotations" || exit 1
else
  echo "== 4/4 跳过 LeRobot 导出（加 --lerobot 才做）"
fi
echo "== 更新数据分布：bash src/command/25_data_stats.sh"

echo "== DONE"
