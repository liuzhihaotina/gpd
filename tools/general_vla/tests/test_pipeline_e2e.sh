#!/usr/bin/env bash
# test_pipeline_e2e.sh — 端到端离线自测（不碰真机）：合成一集手动采集 → build_dataset → annotate → LeRobot → relabel
#
#   bash tests/test_pipeline_e2e.sh
#
# 断言：
#   1. 合成集被 build_dataset 收进 data/episodes（没被 excluded）
#   2. 转移里**包含松开那一步**（ID1 单步下降 ≥100）——证明搬运/放置进了训练数据
#   3. annotate 判出 close/lift/transport/release，验收门对该任务 PASS
#   4. LeRobot 里该集的任务串含 "left"（每集自己的任务串写进去了）
set -uo pipefail
GV="$(cd "$(dirname "$0")/.." && pwd)"
DG=/home/dir/ws/tools/diffusion_grasp
STAMP=20991231_888888
EP="$DG/data/collect/$(date +%Y%m%d)/episodes/$STAMP"
MAP="$GV/data/task_batches/_e2e_test.json"
LER="$GV/data/_e2e_lerobot"
FAIL=0
cleanup() {
  rm -rf "$EP" "$LER" "$MAP" "$GV/data/annotations/${STAMP}_manual.json" 2>/dev/null
  (cd "$DG" && python3 scripts/build_dataset.py >/dev/null 2>&1)
}
trap cleanup EXIT
say() { printf '  %-46s %s\n' "$1" "$2"; }
ok()  { say "$1" "ok"; }
bad() { say "$1" "FAIL"; FAIL=1; }

echo "== 1/5 造合成集（手动走位 + 手动松爪，无 placed 标签）"
python3 - "$EP" "$MAP" <<'PY'
import json, pathlib, sys, time
from PIL import Image
sys.path.insert(0, '/home/dir/ws/tools/diffusion_grasp/scripts')
import arm_kinematics as K
ep, mapf = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
(ep / 'frames').mkdir(parents=True, exist_ok=True)
HOME = {'1': 220, '2': 500, '3': 112, '4': 829, '5': 591, '6': 496}


def pose(x, y, z, id1, pitch=170):
    p = K.ik(x, y, z, pitch)
    assert p, (x, y, z)
    return {**{k: int(v) for k, v in p.items()}, '1': id1, '2': 500}


rows = [('home', HOME)]
# 下降接近（每步 ~10mm，模拟 z-10）
for z in (0.105, 0.085, 0.065, 0.045, 0.032):
    rows.append(('manual', pose(0.20, 0.00, z, 220)))
rows.append(('after_close', pose(0.20, 0.00, 0.030, 520)))
rows.append(('after_lift', pose(0.20, 0.00, 0.075, 520)))
# 搬运（每步 15mm y 方向）
for y in (-0.015, -0.030, -0.045, -0.060):
    rows.append(('manual', pose(0.20, y, 0.075, 520)))
# 下降放置
for z in (0.055, 0.045, 0.036):
    rows.append(('manual', pose(0.20, -0.060, z, 520)))
# 手动松爪（520 → 280，降 240 ≥100 才算松开）
rows.append(('manual', pose(0.20, -0.060, 0.036, 280)))
# 抬离
rows.append(('manual', pose(0.20, -0.060, 0.090, 280)))

with (ep / 'steps.jsonl').open('w') as f:
    for i, (tag, ax) in enumerate(rows):
        img = f'{i:03d}.jpg'
        Image.new('RGB', (320, 240), (40 * i % 255, 120, 200)).save(ep / 'frames' / img)
        (ep / 'frames' / f'{i:03d}_ext.jpg').write_bytes((ep / 'frames' / img).read_bytes())
        (ep / 'frames' / f'{i:03d}_depth_rgb.png').write_bytes((ep / 'frames' / img).read_bytes())
        f.write(json.dumps({'ts': '00:00:%02d' % i, 'kind': 'snapshot', 'tag': tag, 'axes': ax,
                            'u': None, 'v': None, 'w': None, 'image': f'frames/{img}',
                            'image_ext': f'frames/{i:03d}_ext.jpg'}) + '\n')
(ep / 'meta.json').write_text(json.dumps({'schema': 'episode_v2', 'kind': 'manual', 'object': 'red_block_30mm',
                                          'background': 'plain', 'lighting': 'normal', 'started': ep.name}))
(ep / 'label.json').write_text(json.dumps({'success': True, 'label_source': 'synthetic_e2e', 'id1_closed': 520}))
t = time.time() + 2
import os
os.utime(ep, (t, t))
mapf.write_text(json.dumps({'task': 'place_side', 'A': 'red_block_30mm', 'B': 'green_block_30mm',
                            'b_at': '中', 'stamp': '_e2e', 'started_at': t - 1}, ensure_ascii=False, indent=1))
print(f'  {len(rows)} 快照')
PY

echo "== 2/5 22 脚本跑前 3 步（不含 LeRobot）"
bash "$GV/src/command/22_build_task_dataset.sh" "$MAP" > /tmp/e2e_22.log 2>&1 || true
tail -6 /tmp/e2e_22.log | sed 's/^/    /'

echo "== 3/5 断言：并入训练集 + 松开那一步在转移里"
python3 - "$DG" "$STAMP" <<'PY' || exit 1
import json, sys
from pathlib import Path
dg, stamp = Path(sys.argv[1]), sys.argv[2]
ep = dg / 'data/episodes' / f'{stamp}_manual'
if not ep.is_dir():
    print('  FAIL 合成集没进 data/episodes'); sys.exit(1)
print('  ok   合成集已并入 data/episodes')
rows = [json.loads(l) for l in (ep / 'steps.jsonl').read_text().split('\n') if l.strip()]
drops = [int(b['axes']['1']) - int(a['axes']['1']) for a, b in zip(rows, rows[1:])]
n_open = sum(1 for d in drops if d <= -100)
print(f'  {"ok" if n_open else "FAIL"}   转移里松开步数 = {n_open}（应 ≥1）')
n_move = sum(1 for a, b in zip(rows, rows[1:])
             if abs(int(b['axes']['6']) - int(a['axes']['6'])) >= 2 or abs(int(b['axes']['4']) - int(a['axes']['4'])) >= 10)
print(f'  {"ok" if n_move >= 4 else "FAIL"}   搬运/放置段的转移数 = {n_move}（应 ≥4）')
sys.exit(0 if (n_open and n_move >= 4) else 1)
PY

echo "== 4/5 断言：阶段判定 + 任务串"
python3 - "$GV" "$STAMP" <<'PY' || exit 1
import json, sys
from pathlib import Path
gv, stamp = Path(sys.argv[1]), sys.argv[2]
ann = json.loads((gv / 'data/annotations' / f'{stamp}_manual.json').read_text())
ph = ann['phases']
need = ['close', 'lift', 'transport', 'release']
miss = [k for k in need if k not in ph]
print(f'  {"ok" if not miss else "FAIL"}   phases = {sorted(ph)}')
print(f'  ok   target_xy = {ann.get("target_xy_mm")}  close_z = {ann.get("close_z_mm")}')
sys.exit(1 if miss else 0)
PY

echo "== 5/5 导出 LeRobot 并检查任务串"
bash "$GV/src/command/22_build_task_dataset.sh" "$MAP" --lerobot > /tmp/e2e_ler.log 2>&1 || true
python3 - "$GV" <<'PY' || exit 1
import json, sys
from pathlib import Path
gv = Path(sys.argv[1])
ler = gv / 'data/lerobot_tasks'
if not (ler / 'meta/tasks.jsonl').exists():
    print('  FAIL 没生成 LeRobot'); sys.exit(1)
tasks = [json.loads(l)['task'] for l in (ler / 'meta/tasks.jsonl').read_text().split('\n') if l.strip()]
hit = [t for t in tasks if 'left' in t and 'green block' in t]
print(f'  {"ok" if hit else "FAIL"}   tasks = {tasks}')
sys.exit(0 if hit else 1)
PY

echo
if [ "$FAIL" = 0 ]; then echo "== E2E PASS"; else echo "== E2E FAIL"; fi
exit "$FAIL"
