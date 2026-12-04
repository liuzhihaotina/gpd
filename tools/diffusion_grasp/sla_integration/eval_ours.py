"""Offline eval of a trained SLA/π0.5 checkpoint on our holdout episodes.

Compares, in raw pulses:
  * per-step action MAE (first action of the predicted horizon vs the recorded next pose)
  * open-loop net error (sum of first actions vs the episode's true net move)

Usage:
  python eval_ours.py --ckpt /root/autodl-tmp/sla/ckpt/train_ours/ours1/1999 --limit 5
"""
from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image

from openpi.training import config as _config
from openpi.policies import policy_config

ORDER = ('2', '3', '4', '5', '6', '1')
PROMPT = 'grasp the object on the table'


def holdout_rows(data: Path):
    rows = list(csv.DictReader(open(data / 'index.csv')))
    out = []
    for r in rows:
        u = r['start_u']
        if u and not 350 <= float(u) < 450:
            out.append(r)
    return out


def high_of(ep: Path, step: dict):
    """cam_high must be the same third-person view the model was trained on.

    Feeding the wrist image into all three slots (what this function used to do) evaluates a
    different model than the one deployed: cam_high is the D435i view for every episode
    collected with --save-ext. Missing external frame -> black slot, which is also how the
    training set stores single-view episodes.
    """
    name = step.get('frame_ext') or step.get('image_ext')
    if name:
        p = ep / 'frames' / name
        if p.exists():
            return np.asarray(Image.open(p).convert('RGB'))
    return np.zeros((480, 848, 3), np.uint8)


SLOT3 = os.environ.get('EVAL_SLOT3', 'wrist').lower()


def slot3_of(ep: Path, step: dict, img):
    """Third image slot: the depth encoding when the run has one (training does), else wrist.

    The model has no slot semantics - pi0 embeds every image with the same SigLIP -
    so this only matters for matching the training distribution.
    """
    if SLOT3 == 'depth':
        stem = Path(step['frame']).stem
        for suf in ('_depth_rgb.png', '_depth_rgb.jpg'):
            p = ep / 'frames' / f'{stem}{suf}'
            if p.exists():
                return np.asarray(Image.open(p).convert('RGB'))
    return img


def obs_of(ep: Path, step: dict) -> dict:
    img = np.asarray(Image.open(ep / 'frames' / step['frame']).convert('RGB'))
    state = np.array([float(step['axes'][k]) / 1000.0 for k in ORDER], np.float32)
    # RepackTransform reads FLAT dataset column names (same as the training loader).
    return {
        'observation.images.cam_high': high_of(ep, step),
        'observation.images.cam_left_wrist': img,
        'observation.images.cam_right_wrist': slot3_of(ep, step, img),
        'observation.state': state,
        'action': np.zeros((50, 6), np.float32),   # repack requires the column; inference ignores it
        'prompt': PROMPT,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--data', type=Path, default=Path('/root/dg/data/episodes'))
    ap.add_argument('--limit', type=int)
    ap.add_argument('--config', default='train_ours',
                    help='training config that produced the checkpoint; B\' checkpoints (action '
                         'expert fully trained) need train_ours_ft or loading fails')
    ap.add_argument('--object', default=None, help='only this object class (e.g. orange_55mm)')
    ap.add_argument('--ids-file', type=Path,
                    help='file with one episode id per line (subset of --data)')
    ap.add_argument('--all', action='store_true',
                    help='evaluate every row of --data/index.csv (use for data/eval_episodes, '
                         'which holds promoted real-robot runs and has no u-based holdout split)')
    args = ap.parse_args()

    cfg = _config.get_config(args.config)
    policy = policy_config.create_trained_policy(
        cfg, args.ckpt, repack_transforms=cfg.data.repack_transforms)

    if args.ids_file:
        want = {l.strip() for l in args.ids_file.read_text().split() if l.strip()}
        rows = [r for r in csv.DictReader(open(args.data / 'index.csv')) if r['id'] in want]
        missing = want - {r['id'] for r in rows}
        if missing:
            print(f'!! {len(missing)} ids not in index.csv: {sorted(missing)[:5]}')
    elif args.all:
        rows = list(csv.DictReader(open(args.data / 'index.csv')))
    elif args.object:
        # object-level check: use every episode of that class, holdout split does not apply
        rows = [r for r in csv.DictReader(open(args.data / 'index.csv')) if r['object'] == args.object]
    else:
        rows = holdout_rows(args.data)
    if args.limit:
        rows = rows[:args.limit]
    have_ext = 0
    for r in rows:
        ep = args.data / r['id']
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        if steps and all((ep / 'frames' / (s.get('frame_ext') or s.get('image_ext') or '_')).exists()
                         for s in steps):
            have_ext += 1
    print(f'slot3={SLOT3}')
    print(f'holdout episodes {len(rows)}  其中外部视角完整 {have_ext} 集'
          + ('' if have_ext == len(rows) else '  ← 其余用黑槽，cam_high 与训练不一致'))

    per_step_err, net_err = [], []
    for r in rows:
        ep = args.data / r['id']
        steps = [json.loads(l) for l in open(ep / 'steps.jsonl') if l.strip()]
        pred, true = [], []
        for s in steps:
            out = policy.infer(obs_of(ep, s))['actions']
            pred.append(np.asarray(out[0]) * 1000.0)
            true.append(np.array([float(s['axes'][k]) + float(s['delta'][k]) for k in ORDER]))
        pred, true = np.array(pred), np.array(true)
        err = np.abs(pred - true)
        per_step_err.append(err)
        net_err.append(np.abs(pred.sum(0) - true.sum(0)))
        net = pred.sum(0) - true.sum(0)          # ORDER = 2,3,4,5,6,1
        print(f'{r["id"]}  n={len(steps):2d}  step MAE ID1 {err[:, 5].mean():5.1f}  '
              f'ID4 {err[:, 2].mean():5.1f}  ID5 {err[:, 4].mean():5.1f}  '
              f'net ID4 {net[2]:+6.0f}  net ID5 {net[4]:+6.0f}  net ID1 {net[5]:+6.0f}', flush=True)

    step = np.concatenate(per_step_err)
    net = np.array(net_err)
    print('\nper-step MAE (pulses)  ' + '  '.join(f'ID{a} {step[:, i].mean():5.1f}'
                                                  for i, a in enumerate(ORDER)))
    print('open-loop net MAE     ' + '  '.join(f'ID{a} {net[:, i].mean():5.1f}'
                                               for i, a in enumerate(ORDER)))


if __name__ == '__main__':
    main()
