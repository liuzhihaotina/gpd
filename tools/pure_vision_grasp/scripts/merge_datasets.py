#!/usr/bin/env python3
"""Build one training manifest across every block position and session.

Layout it expects (created by ``collect_one_episode.sh`` and
``organize_dataset.py``)::

    抓取红木块序列集合/
      位置1/
        动作序列_微调到能抓.md      hand-tuned sequence for this position
        采集_20261028/              one session dir per collection run
          manifest.json             produced by organize_dataset.py
          episodes/  rejected/  legacy/
        采集_20261102/              re-sampled days later -> its own session
      位置2/
        采集_20261030/
          ...

Why sessions instead of one growing folder: a later top-up run has different
block placement, possibly a different sequence file and a different gripper
zero, so its metadata must not overwrite the earlier run's.

Output (written to the dataset root):

    manifest_all.json   every episode with position / session / success / numbers
    labels_all.csv      the same as a table
    stats.txt           coverage summary, including which axes each split uses

Usage
-----
    python3 scripts/merge_datasets.py data/抓取红木块序列集合
"""
from __future__ import annotations

import argparse
import csv
import json
import re
from pathlib import Path

POSITION = re.compile(r'^位置(\d+)$')
SESSION = re.compile(r'^采集_(\d{8})(?:_.+)?$')   # 允许 采集_20261030_横向 这类带说明的会话名


def collect(root):
    rows = []
    for position_dir in sorted(p for p in root.iterdir() if p.is_dir() and POSITION.match(p.name)):
        position = int(POSITION.match(position_dir.name).group(1))
        for session_dir in sorted(p for p in position_dir.iterdir()
                                  if p.is_dir() and SESSION.match(p.name)):
            manifest_path = session_dir / 'manifest.json'
            if not manifest_path.exists():
                continue
            manifest = json.loads(manifest_path.read_text())
            for entry in manifest.get('episodes', []):
                rows.append({
                    'position': position,
                    'session': session_dir.name,
                    'id': entry['id'],
                    'bucket': entry['bucket'],
                    'background': entry.get('background'),
                    'success': entry.get('success'),
                    'label_source': entry.get('label_source'),
                    'reason': entry.get('reason'),
                    'pose_verdict': entry.get('pose_verdict'),
                    'block_minus_left': entry.get('block_minus_left'),
                    'block_minus_right': entry.get('block_minus_right'),
                    'id1_stall': entry.get('id1_stall'),
                    'rows': entry.get('rows'),
                    'actions': entry.get('actions'),
                    'snapshots': entry.get('snapshots'),
                    'images': entry.get('images'),
                    'path': str((session_dir / entry['path']).relative_to(root)),
                })
    return rows


def axis_coverage(root, rows):
    """Which servo axes actually appear in the commands of each split."""
    buckets = {}
    for row in rows:
        episode_dir = root / row['path']
        steps = episode_dir / 'steps.jsonl'
        if not steps.exists():
            continue
        axes = buckets.setdefault(row['bucket'], {})
        for line in steps.read_text().splitlines():
            if not line.strip():
                continue
            try:
                item = json.loads(line)
            except json.JSONDecodeError:
                continue
            if item.get('kind') != 'action':
                continue
            for axis in (item.get('action') or {}):
                axes[axis] = axes.get(axis, 0) + 1
    return buckets


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('root', nargs='?', default='.')
    args = parser.parse_args(argv)
    root = Path(args.root).resolve()

    rows = collect(root)
    rows.sort(key=lambda r: (r['position'], r['session'], r['id']))
    buckets = {}
    for row in rows:
        info = buckets.setdefault(row['bucket'], {'episodes': 0, 'transitions': 0, 'images': 0})
        info['episodes'] += 1
        info['transitions'] += row.get('actions') or 0
        info['images'] += row.get('images') or 0
    coverage = axis_coverage(root, rows)

    (root / 'manifest_all.json').write_text(json.dumps(
        {'schema': 'grasp_dataset_all_v1', 'buckets': buckets,
         'axis_usage_per_bucket': coverage, 'episodes': rows},
        ensure_ascii=False, indent=1))
    if rows:
        with (root / 'labels_all.csv').open('w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    lines = [f'总集数={len(rows)}  位置数={len({r["position"] for r in rows})} '
             f'会话数={len({(r["position"], r["session"]) for r in rows})}']
    for bucket, info in sorted(buckets.items()):
        lines.append(f'  {bucket:<9} 集={info["episodes"]:<3} 转移={info["transitions"]:<4} '
                     f'图像={info["images"]:<4} 动作轴={dict(sorted(coverage.get(bucket, {}).items()))}')
    text = '\n'.join(lines)
    (root / 'stats.txt').write_text(text + '\n')
    print(text)
    for row in rows:
        print(f"  位置{row['position']} {row['session']} {row['id']:<28} "
              f"{row['bucket']:<9} success={str(row['success']):<5} id1={row['id1_stall']}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
