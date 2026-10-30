#!/usr/bin/env python3
"""Turn the existing wrist-camera PNGs into an (image, scalars) dataset for the CNN policy.

Why: the scalar observation compresses "where is the block, how big is it, how far
is it from the fingertips" into six numbers that all drift with pose, background
and lighting.  2026-10-30 showed the consequence on the real arm: a block placed
4 cm to the left produced a blended action that was both too deep and too far
forward, ending in a table collision.  The image keeps that information intact.

Everything here reuses ``load_dataset.load_episode`` for the transition
bookkeeping, so the CNN sees exactly the same 1347 transitions as the MLP and the
two can be compared directly.

Observation
-----------
image   : 2 x 75 x 160  (grayscale, red channel) of the wrist frame cropped to
          rows 100..400 -- the top 100 rows are bare table.
scalars : step/40, prev action d3..d6 /100          (5 numbers)

Usage
-----
    python3 scripts/img_dataset.py --stats
    python3 scripts/img_dataset.py --out /tmp/imgcache.npz
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from load_dataset import load_episode  # noqa: E402

CROP_TOP = 100          # rows above this are empty table on a 640x400 frame
OUT_W, OUT_H = 160, 75  # 480x300 crop -> 160x75 keeps the block a few pixels wide


def encode(path):
    """640x400 PNG -> float32 2x75x160 in [0, 1] (gray, red)."""
    img = Image.open(path).convert('RGB')
    img = img.crop((0, CROP_TOP, img.width, img.height)).resize((OUT_W, OUT_H), Image.BILINEAR)
    arr = np.asarray(img, dtype=np.float32) / 255.0
    gray = arr.mean(axis=2)
    red = arr[:, :, 0]
    return np.stack([gray, red]).astype(np.float32)


def episode_entries(dataset_dir, bucket='episodes'):
    root = Path(dataset_dir)
    for name in ('manifest.json', 'manifest_all.json'):
        if (root / name).exists():
            manifest = json.loads((root / name).read_text())
            break
    else:
        raise SystemExit(f'{root} 下没有 manifest.json / manifest_all.json，先跑 organize_dataset.py')
    return [root / e['path'] for e in manifest['episodes']
            if bucket == 'all' or e['bucket'] == bucket]


def build(dataset_dir, bucket='episodes', limit=None):
    """Return (images uint8 [N,2,H,W], scalars [N,5], actions [N,5], episode_ids)."""
    images, scalars, actions, episode_ids, poses, skipped = [], [], [], [], [], 0
    for dirs in episode_entries(dataset_dir, bucket):
        rows = [json.loads(line) for line in
                (Path(dirs) / 'steps.jsonl').read_text().splitlines() if line.strip()]
        snapshots = [r for r in rows if r.get('kind') == 'snapshot']
        episode = load_episode(dirs)
        prev = {}
        for index, transition in enumerate(episode['transitions']):
            snap = snapshots[index] if index < len(snapshots) else None
            name = (snap or {}).get('image')
            path = Path(dirs) / name if name else None
            if path is None or not path.exists():
                skipped += 1
                prev = transition['action'] or {}
                continue
            step_scalar = min(index, 40) / 40.0
            prev_scalar = [float(prev.get(a, 0)) / 100.0 for a in ('3', '4', '5', '6')]
            vector = [step_scalar] + prev_scalar
            act = transition['action'] or {}
            target = [float(act.get(a, 0)) / 100.0 for a in ('3', '4', '5', '6')]
            target.append(1.0 if '1' in act else 0.0)
            axes = (snap or {}).get('axes') or {}
            images.append((encode(path) * 255).astype(np.uint8))
            poses.append([float(axes.get(a, 0)) for a in ('3', '4', '5', '6')])
            scalars.append(vector)
            actions.append(target)
            episode_ids.append(str(dirs))
            prev = act
        if limit and len(images) >= limit:
            break
    return (np.stack(images) if images else np.zeros((0, 2, OUT_H, OUT_W), np.uint8),
            np.asarray(scalars, np.float32), np.asarray(actions, np.float32),
            episode_ids, skipped, np.asarray(poses, np.float32))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dataset', default='data/抓取红木块序列集合')
    parser.add_argument('--bucket', default='episodes')
    parser.add_argument('--stats', action='store_true')
    parser.add_argument('--out', help='save a npz cache for training')
    args = parser.parse_args(argv)

    images, scalars, actions, episode_ids, skipped, poses = build(args.dataset, args.bucket)
    if args.out:
        np.savez_compressed(args.out, images=images, scalars=scalars,
                            actions=actions, episodes=np.array(episode_ids),
                            poses=poses)
        print(f'已写入 {args.out}')
    if args.stats or not args.out:
        print(f'样本 {len(images)}  集数 {len(set(episode_ids))}  缺图跳过 {skipped}')
        if len(images):
            print(f'图像 {images.shape}  {images.nbytes / 1e6:.1f} MB')
            print(f'标量 {scalars.shape}  动作 {actions.shape}')
            print(f'闭合样本 {int(actions[:, 4].sum())}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
