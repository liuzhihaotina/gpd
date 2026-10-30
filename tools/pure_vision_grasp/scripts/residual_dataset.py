#!/usr/bin/env python3
"""Relabel the recordings as "how far am I still from this episode's grasp pose".

Why
---
The old labels were the per-step commanded deltas.  Two things were wrong with
them (measured 2026-10-30):

1. They are not aligned in time.  The demonstrator sometimes puts the whole
   descent into step 0 and sometimes into step 1 (demo ID5 first step is -72..-94
   in some episodes and 0 in others).  Regressing those with MSE averages the
   peaks into one small step, so the policy asks for -92 over 16 steps while the
   demonstration needs -141, and it stops 57 pulses short without ever closing.
2. They encode "replay this template", not "correct towards the grasp pose".  A
   step label of -18 means nothing about where the block currently is.

The remaining-distance label fixes both: it is a function of where the arm is
*now*, so it cannot be averaged away, and it goes to zero exactly at the grasp
pose, which also gives the closing rule for free.

    target = final pose of this episode - current pose        (pulse, 4 axes)
    close  = 1 once every axis is inside its executor tolerance

Per-axis tolerance matches ``run_recorded_sequence.tol_for`` so the label and the
executor agree on what "arrived" means.

Usage
-----
    python3 scripts/residual_dataset.py --stats
    python3 scripts/residual_dataset.py --out data/cache/residual_v1.npz
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from img_dataset import encode, episode_entries          # noqa: E402
from load_dataset import load_episode                    # noqa: E402

AXES = ('3', '4', '5', '6')
# Same numbers move_to() uses before it declares arrival.
TOL = {'3': 10, '4': 12, '5': 15, '6': 10}


def position_of(path):
    import re
    found = re.search(r'位置(\d)', str(path))
    return int(found.group(1)) if found else 0


def consensus_grasp_pose(dataset_dir, bucket='episodes'):
    """Per-position grasp pose = median final pose of that position's good episodes.

    Using each episode's own final pose makes the label inconsistent: position 3
    episodes stop anywhere between ID5 426 and 487 (61 pulse spread, because some
    ended at ``top_edge``), so the same picture had different labels and the model
    predicted a *positive* depth residual while sitting 57 pulse too high.
    """
    import statistics
    finals = {}
    for dirs in episode_entries(dataset_dir, bucket):
        label_path = Path(dirs).parent / 'label.json'
        info = json.loads(label_path.read_text()) if label_path.exists() else {}
        if info.get('success') is False:
            continue
        if info.get('grasp_quality') not in (None, 'good'):
            continue
        rows = [json.loads(line) for line in
                (Path(dirs) / 'steps.jsonl').read_text().splitlines() if line.strip()]
        snaps = [r for r in rows if r.get('kind') == 'snapshot' and r.get('axes')]
        if len(snaps) < 4:
            continue
        finals.setdefault(position_of(dirs), []).append(
            {a: int(snaps[-1]['axes'][a]) for a in AXES})
    return {pos: {a: int(statistics.median([f[a] for f in group])) for a in AXES}
            for pos, group in finals.items()}


def build(dataset_dir, bucket='episodes', with_images=True, absolute=False):
    """``absolute`` predicts the grasp pose itself (pulse/1000) instead of the
    remaining distance.  The remaining distance is dominated by frames that are
    already at the goal, so plain regression shrinks every prediction towards
    zero: measured 2026-10-30, a true -137 pulse depth residual came back as -48
    and -46 as -11, and the arm then closes ~50 pulse too high.  The grasp pose
    itself is a large constant per block position, which a network cannot shrink
    away because the pose input already fixes the scale.
    """
    images, scalars, targets, closes, episodes, poses = [], [], [], [], [], []
    skipped = 0
    consensus = consensus_grasp_pose(dataset_dir, bucket)
    print('共识抓取位:', consensus)
    for dirs in episode_entries(dataset_dir, bucket):
        rows = [json.loads(line) for line in
                (Path(dirs) / 'steps.jsonl').read_text().splitlines() if line.strip()]
        snaps = [r for r in rows if r.get('kind') == 'snapshot' and r.get('axes')]
        if len(snaps) < 4:
            skipped += 1
            continue
        end = consensus.get(position_of(dirs)) or {a: int(snaps[-1]['axes'][a]) for a in AXES}
        episode = load_episode(dirs)
        for index, snap in enumerate(snaps[:-1]):
            name = snap.get('image')
            path = Path(dirs) / name if name else None
            if with_images and (path is None or not path.exists()):
                continue
            current = {a: int(snap['axes'][a]) for a in AXES}
            remaining = {a: end[a] - current[a] for a in AXES}
            prev = (episode['transitions'][index]['prev_action']
                    if index < len(episode['transitions']) else {})
            if with_images:
                images.append((encode(path) * 255).astype(np.uint8))
            scalars.append([float(prev.get(a, 0)) / 100.0 for a in AXES])
            targets.append([(end[a] / 1000.0 if absolute else remaining[a] / 100.0)
                            for a in AXES])
            closes.append(1.0 if all(abs(remaining[a]) <= TOL[a] for a in AXES) else 0.0)
            episodes.append(str(dirs))
            poses.append([float(current[a]) for a in AXES])
    if with_images:
        images = np.stack(images) if images else np.zeros((0, 2, 75, 160), np.uint8)
    return (images, np.asarray(scalars, np.float32), np.asarray(targets, np.float32),
            np.asarray(closes, np.float32), episodes, np.asarray(poses, np.float32))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dataset', default='data/抓取红木块序列集合')
    parser.add_argument('--bucket', default='episodes')
    parser.add_argument('--out')
    parser.add_argument('--stats', action='store_true')
    parser.add_argument('--no-images', action='store_true')
    parser.add_argument('--absolute', action='store_true', help='标签改成抓取位绝对值')
    args = parser.parse_args(argv)
    images, scalars, targets, closes, episodes, poses = build(
        args.dataset, args.bucket, with_images=not args.no_images, absolute=args.absolute)
    print(f'样本 {len(targets)}  集数 {len(set(episodes))}  '
          f'按位置 {dict(sorted({p: sum(1 for e in episodes if position_of(e) == p) for p in set(position_of(e) for e in episodes)}.items()))}')
    print(f'close=1 的样本 {int(closes.sum())}  ({closes.mean() * 100:.0f}%)')
    for i, axis in enumerate(AXES):
        v = np.abs(targets[:, i]) * 100
        print(f'  ID{axis}: 中位 |剩余| {np.median(v):5.0f}  90% 分位 {np.percentile(v, 90):5.0f}  '
              f'max {v.max():5.0f} pulse')
    if args.out:
        np.savez_compressed(args.out, absolute=args.absolute,
                            images=images, scalars=scalars, targets=targets,
                            closes=closes, episodes=np.array(episodes), poses=poses)
        print(f'已写入 {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
