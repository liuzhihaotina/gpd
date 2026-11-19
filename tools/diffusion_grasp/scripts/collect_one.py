#!/usr/bin/env python3
"""One command for a manual collection session: place -> collect -> verdict.

For every episode it
  1. shows the 3x3 coverage for this object and which cell is emptiest,
  2. measures the current placement with the detector (u/v) and warns if this cell
     already has enough,
  3. runs collect_manual.py --n 1 (you do the episode),
  4. reads the episode back and prints ONE verdict: useful or not, and why,
  5. counts useful placements into the coverage (data/collect/_placements.jsonl).

    python3 scripts/collect_one.py --object little_orange_45mm --prompt "a little orange"

Keys: Enter = measure + collect one episode, q = quit.
No expert controller is involved; only the detector and the camera are used.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')

import check_collect_spec as C                            # noqa: E402
import collect_expert as CE                               # noqa: E402
from detect_client import make_detector                   # noqa: E402
from probe_any import DetectorChannel                     # noqa: E402

PLACEMENTS = CE.COLLECT / '_placements.jsonl'


def ts_key(name: str) -> str:
    """'ep_001_20261029_001156' and '20261029_001156_scripted' both key to '20261029_001156'."""
    m = re.search(r'(\d{8}_\d{6})', name)
    return m.group(1) if m else name


def episode_placements(obj, kind: str | None = None):
    """{episode name: (u, v)} from each episode's detections.jsonl.

    kind filters on meta.json "kind" (manual / dagger / expert).
    """
    out = {}
    dets = list(CE.COLLECT.glob('*/*/*/detections.jsonl')) + \
        list((CE.COLLECT.parent / 'episodes').glob('*/detections.jsonl'))
    for det in dets:
        meta = det.parent / 'meta.json'
        if not meta.exists():
            continue
        m = json.loads(meta.read_text())
        real = m.get('object') or (m.get('index') or {}).get('object')
        if real != obj or (kind and m.get('kind') != kind):
            continue
        for line in det.open():
            try:
                r = json.loads(line).get('features') or {}
            except json.JSONDecodeError:
                continue
            if r.get('u') is not None and r.get('v') is not None:
                out[ts_key(det.parent.name)] = (r['u'], r['v'])
                break
    return out


def cell_counts(obj, law, kind: str | None = None):
    """One vote per episode. Placement checks in _placements.jsonl are history only:
    counting them too inflated the grid (10 episodes showed as 16)."""
    counts = {(i, j): 0 for i, j, *_ in CE.cells(law)}
    for u, v in episode_placements(obj, kind).values():
        c = CE.cell_of(law, u, v)
        if c:
            counts[c] += 1
    return counts


def show(counts, law, target, obj):
    grid = {(i, j): (ua, ub, va, vb) for i, j, ua, ub, va, vb in CE.cells(law)}
    print(f'\n{obj}  覆盖（每格 {target} 集，! = 还差）：')
    for j in range(3):
        cells = []
        for i in range(3):
            ua, ub, va, vb = grid[(i, j)]
            c = counts[(i, j)]
            cells.append(f'u{ua:.0f}-{ub:.0f}:{c:2d}{"!" if c < target else " "}')
        print(f'   v{grid[(0, j)][2]:.0f}-{grid[(0, j)][3]:.0f}  ' + '   '.join(cells))
    best = min(counts, key=lambda c: (counts[c], c[1], c[0]))
    ua, ub, va, vb = grid[best]
    print(f'建议：u≈{(ua + ub) / 2:.0f} v≈{(va + vb) / 2:.0f}（该格 {counts[best]} 集）')


def record_placement(ep: Path, feat: dict) -> bool:
    """Store the placement measured BEFORE collecting into the episode itself.

    Coverage reads one u/v per episode from detections.jsonl, so this makes the grid
    independent of whether collect_manual received --prompt.
    """
    try:
        with (ep / 'detections.jsonl').open('a') as fh:
            fh.write(json.dumps({'i': -1, 'frame': '', 'precheck': True,
                                 'features': {'u': feat['u'], 'v': feat['v'], 'w': feat.get('w'),
                                              'score': feat.get('score'), 'status': 'PRECHECK'}}) + '\n')
        return True
    except OSError:
        return False


def newest_episode(since: float):
    """Newest episode dir created after `since` that actually recorded something."""
    best, best_t = None, 0.0
    for p in CE.COLLECT.glob('*/*/*/steps.jsonl'):
        t = p.stat().st_mtime
        if t <= since or t <= best_t:
            continue
        try:
            if not p.read_text().strip():
                continue          # crashed spawn: empty steps.jsonl
        except OSError:
            continue
        best, best_t = p.parent, t
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object', required=True)
    ap.add_argument('--prompt', required=True, help='what the detector looks for, e.g. "a little orange"')
    ap.add_argument('--detector', choices=('cloud', 'local'), default='cloud')
    ap.add_argument('--target', type=int, default=5, help='episodes wanted per cell')
    args = ap.parse_args()

    law = json.loads(CE.E.LAW.read_text())
    ref = C.reference(list(C.csv.DictReader(open(ROOT / 'data/episodes/index.csv'))), set()).get(args.object)

    with make_detector(args.detector) as detector:
        tmp = CE.COLLECT / '_precheck'
        shutil.rmtree(tmp, ignore_errors=True)
        (tmp / 'frames').mkdir(parents=True)
        while True:
            counts = cell_counts(args.object, law)
            show(counts, law, args.target, args.object)
            key = input('\n摆好物体、机械臂在 HOME：回车=测量并采一集  q=结束 > ').strip().lower()
            if key == 'q':
                break
            # The Pi step server allows one client at a time: measure, then let go
            # before collect_manual.py takes the lock.
            with DetectorChannel(detector, args.prompt, tmp) as ch:
                f = ch.call({'cmd': 'features'})
            if f.get('u') is None:
                print('   检测不到物体：挪到画面中间再试')
                continue
            cell = CE.cell_of(law, f['u'], f['v'])
            if cell is None:
                print(f'   u={f["u"]:.0f} v={f["v"]:.0f} 在标定范围外，往里挪一点')
                continue
            have = counts[cell]
            print(f'   u={f["u"]:.0f} v={f["v"]:.0f} → 格 {cell}，已有 {have}/{args.target}')
            if have >= args.target:
                if input('   这一格已经够了，继续采吗？(y/N) > ').strip().lower() != 'y':
                    continue

            print('   >>> 现在由 collect_manual 接管，采完自动回到这里')
            t0 = time.time()
            # No --prompt here on purpose: collect_manual would start a SECOND detector
            # on the same GPU while ours is alive (2026-11-09: 'detect_server exited before
            # it was ready'). Coverage no longer needs it - record_placement() stores the
            # u/v we already measured.
            rc = subprocess.run([sys.executable, str(HERE / 'collect_manual.py'),
                                 '--object', args.object, '--n', '1'], check=False).returncode
            ep = newest_episode(t0)
            if ep is None:
                print(f'   采集没有产生数据（退出码 {rc}：可能被中断，或另一进程占着舵机锁）')
                continue
            record_placement(ep, f)
            label = {}
            if (ep / 'label.json').exists():
                label = json.loads((ep / 'label.json').read_text())
            fails, info = C.check_episode(ep, ref=ref, raw=True)
            ok = label.get('success') is True and not fails
            print(f'   本集：目录={ep.name}  成功={label.get("success")}  '
                  f'{info.get("n")} 步  闭合净 {info.get("net1", 0):+.0f}  '
                  f'ID1 终值 {info.get("id1_end", 0):.0f}  ID5 最低 {info.get("id5_min", 0):.0f}')
            for w in info.get('warn', []):
                print(f'   提示：{w}（不影响判定）')
            if ok:
                print('   判定：有用 ✓')
            else:
                print('   判定：没用 ✗ —— ' + ('; '.join(fails) if fails else 'label 标为未成功'))
            if ok:
                PLACEMENTS.parent.mkdir(parents=True, exist_ok=True)
                with PLACEMENTS.open('a') as fh:
                    fh.write(json.dumps({'object': args.object, 'u': f['u'], 'v': f['v'],
                                         'ts': time.strftime('%Y%m%d_%H%M%S')}) + '\n')
                counts[cell] += 1
                print(f'   覆盖：格 {cell} → {counts[cell]}/{args.target}')
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    main()
