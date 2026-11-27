#!/usr/bin/env python3
"""Promote a successful real-robot run into a fixed offline evaluation episode.

    python3 scripts/promote_run.py --run data/real_runs/v2_20261119_130806
    python3 scripts/promote_run.py --run data/real_runs/v2_20261119_130806 --dry-run

A validation run is the best kind of evaluation data we can get: same camera, same guards, the
model actually drove the arm, and it never enters training. Promoting it means the offline
smoke test measures the deployed input pipeline (cam_high = D435i) instead of replayed demos.

Refuses unless:
  * result.json says success == True and outcome == close
  * every step has a D435i frame (otherwise cam_high would be a black slot)
  * at least 5 steps
  * the run is NOT already part of the training set (no leakage)

Writes into data/eval_episodes/<id>/ with the training-set layout, and maintains
data/eval_episodes/index.csv.
"""
from __future__ import annotations

import argparse
import csv
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = ROOT / 'data/eval_episodes'
ORDER = ('2', '3', '4', '5', '6', '1')
FIELDS = ['id', 'source', 'object', 'background', 'lighting', 'start_u', 'start_w', 'start_id2',
          'n_transitions', 'net_id1', 'net_id2', 'net_id3', 'net_id4', 'net_id5', 'net_id6',
          'id1_closed', 'grip', 'label_source', 'label_pending', 'success', 'policy_model',
          'sequence_file', 'collected_at', 'source_path']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', type=Path, help='run directory (required unless --prune)')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--force', action='store_true', help='overwrite an existing eval episode')
    ap.add_argument('--prune', action='store_true',
                    help='drop eval episodes whose timestamp is in the training set (leakage)')
    args = ap.parse_args()

    if args.prune:
        train = {r['id'][:15] for r in csv.DictReader((ROOT / 'data/episodes/index.csv').open())}
        rows = list(csv.DictReader((OUT / 'index.csv').open()))
        keep, drop = [], []
        for r in rows:
            stamp = r['id'][3:] if r['id'].startswith('v2_') else r['id']
            (drop if stamp[:15] in train else keep).append(r)
        for r in drop:
            shutil.rmtree(OUT / r['id'], ignore_errors=True)
        with (OUT / 'index.csv').open('w', newline='') as fh:
            w = csv.DictWriter(fh, FIELDS)
            w.writeheader()
            w.writerows(keep)
        print(f'剔除泄漏 {len(drop)} 集，保留 {len(keep)} 集')
        return

    if args.run is None:
        raise SystemExit('需要 --run（或 --prune）')
    run = args.run if args.run.is_absolute() else ROOT / args.run
    res_p, steps_p = run / 'result.json', run / 'steps.jsonl'
    if not res_p.exists() or not steps_p.exists():
        raise SystemExit(f'{run} 不是完整的 run（缺 result.json / steps.jsonl）')
    res = json.loads(res_p.read_text())
    steps = [json.loads(l) for l in steps_p.open() if l.strip()]

    if res.get('success') is not True or res.get('outcome') != 'close':
        raise SystemExit(f'只有成功且 outcome=close 的集能转：success={res.get("success")} '
                         f'outcome={res.get("outcome")}')
    if len(steps) < 5:
        raise SystemExit(f'步数太少（{len(steps)}），不构成一集')
    missing = [s['frame'] for s in steps
               if not (run / 'frames' / f"{Path(s['frame']).stem}_ext.jpg").exists()]
    if missing:
        raise SystemExit(f'{len(missing)} 步没有 D435i 帧（cam_high 会是黑槽）：{missing[:3]}')

    rid = run.name
    # Compare by timestamp: run dirs are v2_20261119_130806, training ids are 20261119_130806_dagger
    stamp = rid[3:] if rid.startswith('v2_') else rid
    train_ids = {r['id'] for r in csv.DictReader((ROOT / 'data/episodes/index.csv').open())}
    if any(i.startswith(stamp) for i in train_ids):
        raise SystemExit(f'{rid} 对应的时间戳已在训练集里，不能当评测集（数据泄漏）')

    dest = OUT / rid
    if dest.exists() and not args.force:
        raise SystemExit(f'{dest} 已存在（--force 覆盖）')

    # step deltas: the recorded next pose is the open-loop target eval_ours compares against
    rows = []
    for i, s in enumerate(steps):
        axes = {k: int(s['axes_before'][k]) for k in '123456'}
        nxt = ({k: int(steps[i + 1]['axes_before'][k]) for k in '123456'}
               if i + 1 < len(steps) else axes)
        rows.append({'kind': 'snapshot', 'tag': f'step{i}', 'axes': axes,
                     'delta': {k: nxt[k] - axes[k] for k in '123456'},
                     'frame': s['frame'], 'image_ext': f"{Path(s['frame']).stem}_ext.jpg"})

    start = json.loads((run / 'start.json').read_text()) if (run / 'start.json').exists() else {}
    obj = res.get('object') or start.get('object') or 'unknown'
    print(f'转评测集：{rid}  {obj}  {len(rows)} 步  ID1 {res.get("id1_after_close")}')
    if args.dry_run:
        print('（--dry-run，未写入）')
        return

    if dest.exists():
        shutil.rmtree(dest)
    (dest / 'frames').mkdir(parents=True)
    for s in steps:
        stem = Path(s['frame']).stem
        # 深度编码图也要带上：深度模型评测时第三个槽必须和训练时一致，
        # 只复制 wrist+ext 会让 EVAL_SLOT3=depth 无处可读（2026-11-28）
        for name in (s['frame'], f'{stem}_ext.jpg',
                     f'{stem}_depth_rgb.png', f'{stem}_depth_rgb.jpg'):
            src = run / 'frames' / name
            if src.exists():
                shutil.copy2(src, dest / 'frames' / name)
    (dest / 'steps.jsonl').write_text('\n'.join(json.dumps(r, ensure_ascii=False) for r in rows) + '\n')
    (dest / 'meta.json').write_text(json.dumps(
        {'schema': 'episode_v2', 'kind': 'eval', 'object': obj,
         'started': start.get('ts') or rid, 'promoted_from': str(run.relative_to(ROOT))},
        ensure_ascii=False, indent=1))
    (dest / 'label.json').write_text(json.dumps(
        {'success': True, 'label_source': 'operator', 'id1_closed': res.get('id1_after_close'),
         'promoted_from': str(run.relative_to(ROOT)),
         'note': 'real-robot validation run, never used for training'}, ensure_ascii=False, indent=1))

    OUT.mkdir(parents=True, exist_ok=True)
    idx = OUT / 'index.csv'
    have = []
    if idx.exists():
        have = list(csv.DictReader(idx.open()))
        have = [r for r in have if r['id'] != rid]
    have.append({
        'id': rid, 'source': 'eval', 'object': obj, 'background': '', 'lighting': '',
        'start_u': round(float(start.get('u') or 0), 1), 'start_w': start.get('w') or 0,
        'start_id2': start.get('start_id2') or '',
        'n_transitions': len(rows), 'net_id1': '', 'net_id2': '', 'net_id3': '', 'net_id4': '',
        'net_id5': '', 'net_id6': '', 'id1_closed': res.get('id1_after_close') or '',
        'grip': 'flat', 'label_source': 'operator', 'label_pending': 'False', 'success': 'True',
        'policy_model': res.get('served_model') or '', 'sequence_file': '',
        'collected_at': rid, 'source_path': str(run.relative_to(ROOT))})
    with idx.open('w', newline='') as fh:
        w = csv.DictWriter(fh, FIELDS)
        w.writeheader()
        w.writerows(have)
    print(f'写入 {dest.relative_to(ROOT)}；评测集现有 {len(have)} 集')


if __name__ == '__main__':
    main()
