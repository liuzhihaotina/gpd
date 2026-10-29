#!/usr/bin/env python3
"""Reorganise a collection directory into a training-ready dataset.

Layout produced
---------------
    <root>/
      README.md          written by this script
      manifest.json      machine-readable index (one entry per episode)
      labels.csv         the same index for humans / spreadsheets
      episodes/          success = true  (usable for training)
        ep_001_<stamp>/
      rejected/          success = false (negative examples, not trained on)
        ep_f01_<stamp>/
      uncertain/         success = null (auto label could not decide; needs a look)
        ep_u01_<stamp>/
      legacy/            incompatible schema (v1, no action rows)
        ep_l01_<stamp>/
      raw/               anything this script did not recognise

Each episode directory keeps its raw files untouched (``steps.jsonl``,
``NNN_*.png``, ``meta.json``, ``label.json``); only the directory name changes so
the split is visible at a glance.

Idempotent: running it twice does not duplicate or renumber anything.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import shutil
import sys
from pathlib import Path

EPISODE_PREFIX = '复现_'
STAMP = re.compile(r'(\d{8}_\d{6})')


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except Exception:
        return default


def session_background(root):
    """Session-level metadata: the table covering is constant per collection run."""
    meta = read_json(Path(root) / 'session.json', {}) or {}
    return meta.get('background')


def classify(episode_dir):
    """Return (bucket, label dict, schema, stats)."""
    rows = []
    steps_path = Path(episode_dir) / 'steps.jsonl'
    if steps_path.exists():
        for line in steps_path.read_text().splitlines():
            if line.strip():
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    actions = [r for r in rows if r.get('kind') == 'action']
    snapshots = [r for r in rows if r.get('kind') == 'snapshot']
    images = sorted(p.name for p in Path(episode_dir).glob('*.png'))
    label = read_json(Path(episode_dir) / 'label.json', {}) or {}
    meta = read_json(Path(episode_dir) / 'meta.json', {}) or {}

    schema = meta.get('schema', 'legacy_v1' if not actions else 'unknown')
    stats = {'rows': len(rows), 'actions': len(actions),
             'snapshots': len(snapshots), 'images': len(images)}
    if not actions or not rows:
        return 'legacy', label, schema, stats
    success = label.get('success')
    if success is True:
        return 'episodes', label, schema, stats
    if success is False:
        return 'rejected', label, schema, stats
    return 'uncertain', label, schema, stats


def next_name(bucket_dir, prefix, index, stamp):
    return bucket_dir / f'{prefix}_{index:03d}_{stamp}'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('root', nargs='?', default='.')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)

    root = Path(args.root).resolve()
    if not root.is_dir():
        print('not a directory:', root)
        return 2

    buckets = {'episodes': ('ep', 'episodes'),
               'rejected': ('ep_f', 'rejected'),
               'uncertain': ('ep_u', 'uncertain'),
               'legacy': ('ep_l', 'legacy'),
               'raw': ('ep_x', 'raw')}
    for _, folder in buckets.values():
        (root / folder).mkdir(exist_ok=True)

    # 收集：递归找所有「集目录」（含 steps.jsonl 或 label.json），
    # 跳过本脚本自己建的四个桶目录及其子目录
    bucket_names = {f for _, f in buckets.values()}
    candidates = []
    for path in sorted(root.rglob('*')):
        if not path.is_dir():
            continue
        parts = set(path.relative_to(root).parts)
        if parts & bucket_names:
            continue                       # 已在桶里，下面单独收集
        if (path / 'steps.jsonl').exists() or (path / 'label.json').exists():
            candidates.append(path)
    for folder in bucket_names:
        for path in sorted((root / folder).rglob('*')):
            if path.is_dir() and ((path / 'steps.jsonl').exists() or (path / 'label.json').exists()):
                candidates.append(path)
    # 深的先处理，避免父目录把子目录连带搬走
    candidates.sort(key=lambda p: len(p.parts), reverse=True)

    session_bg = session_background(root)
    seen, entries = set(), []
    counters = {bucket: 0 for bucket in buckets}
    for path in candidates:
        if path in seen:
            continue
        seen.add(path)
        bucket, label, schema, stats = classify(path)
        if bucket == 'raw' and not stats['images'] and not stats['rows']:
            continue
        counters[bucket] += 1
        prefix, folder = buckets[bucket]
        match = STAMP.search(path.name)
        stamp = match.group(1) if match else path.name
        existing = [p for p in (root / folder).iterdir() if p.is_dir() and STAMP.search(p.name)
                    and STAMP.search(p.name).group(1) == stamp]
        if existing:
            target = existing[0]                     # 已经整理过
            if path != target and not args.dry_run:
                print(f'  note: {path.name} 与 {target.name} 重复，人工确认后再处理')
                continue
        else:
            target = next_name(root / folder, prefix, counters[bucket], stamp)
            if not args.dry_run:
                shutil.move(str(path), str(target))
        entries.append({
            'id': target.name, 'bucket': bucket, 'schema': schema,
            'background': label.get('background') or session_bg,
            'success': label.get('success'),
            'label_source': label.get('label_source'),
            'reason': label.get('reason'),
            'pose_verdict': label.get('pose_verdict'),
            'block_minus_left': label.get('block_minus_left'),
            'block_minus_right': label.get('block_minus_right'),
            'id1_stall': label.get('id1_stall'),
            'path': str(target.relative_to(root)),
            **stats,
        })

    entries.sort(key=lambda row: (row['bucket'], row['id']))
    counted = {}
    for row in entries:
        counted.setdefault(row['bucket'], []).append(row)

    summary = {bucket: {'episodes': len(rows),
                        'transitions': sum(r['actions'] for r in rows),
                        'images': sum(r['images'] for r in rows)}
               for bucket, rows in counted.items()}

    if not args.dry_run:
        (root / 'manifest.json').write_text(json.dumps(
            {'schema': 'grasp_dataset_v1', 'buckets': summary, 'episodes': entries},
            ensure_ascii=False, indent=1))
        with (root / 'labels.csv').open('w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(entries[0].keys()))
            writer.writeheader()
            writer.writerows(entries)

    print(json.dumps(summary, ensure_ascii=False, indent=1))
    for row in entries:
        print(f"  [{row['bucket']:<8}] {row['id']:<28} success={str(row['success']):<5} "
              f"actions={row['actions']:<3} images={row['images']:<3} "
              f"id1={row['id1_stall']} pose={row['pose_verdict']}")
    if args.dry_run:
        print('(dry-run: 没有移动文件)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
