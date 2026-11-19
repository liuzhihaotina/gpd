#!/usr/bin/env python3
"""Offline open-loop check of a v2 policy checkpoint, per episode.

Why: the eval split in train_v2.py keeps only episodes with a HOME detection
(start_u outside --in-range) as holdout. 212 of the 339 episodes (all manual
collections, including every 2026-11-08 episode) have no u0, so they always land
in train and the holdout metrics say nothing about them. This script replays a
checkpoint over a chosen subset (default: the newest collections) and compares
the accumulated predicted net move per axis with what the operator actually did.

Open loop = each step feeds the recorded frame and recorded pose, never the
predicted pose; the per-step first-horizon deltas are summed over the episode.
That isolates "did the policy learn this episode's overall motion" from
closed-loop drift.

Usage:
    python3 scripts/check_new_eps.py --model models/v5_all_20261108/model.pth
    python3 scripts/check_new_eps.py --model M --prefix 20261108 --csv /tmp/v5_new.csv
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import torch
from PIL import Image

from policy_v2 import AXES, image_uint8, load, normalise, pose_vector

ROOT = Path(__file__).resolve().parent.parent
I1, I5 = AXES.index('1'), AXES.index('5')


def episode_rows(data_dir: Path, prefix: str | None):
    rows = list(csv.DictReader(open(data_dir / 'index.csv')))
    if prefix:
        rows = [r for r in rows if r['id'].startswith(prefix)]
    return rows


def replay(model, blob, data_dir: Path, ep_id: str, device):
    steps = [json.loads(l) for l in open(data_dir / ep_id / 'steps.jsonl') if l.strip()]
    mean = torch.tensor(blob['delta_mean'], device=device).float()
    std = torch.tensor(blob['delta_std'], device=device).float()
    pred = np.zeros(len(AXES))
    imgs, poses = [], []
    for s in steps:
        imgs.append(torch.from_numpy(image_uint8(Image.open(data_dir / ep_id / 'frames' / s['frame']))))
        poses.append(torch.from_numpy(pose_vector(s['axes'])))
    with torch.no_grad():
        for k in range(0, len(steps), 32):
            img = normalise(torch.stack(imgs[k:k + 32]).to(device))
            pose = torch.stack(poses[k:k + 32]).to(device)
            d = model(img, pose)[:, 0, :] * std + mean      # first horizon step
            pred += d.sum(0).double().cpu().numpy()
    axes0, axes1 = steps[0]['axes'], steps[-1]['axes']
    true = np.array([float(axes1[a]) - float(axes0[a]) for a in AXES])
    id5_path = [float(s['axes']['5']) for s in steps]
    return pred, true, min(id5_path), len(steps)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', type=Path, required=True)
    ap.add_argument('--data', type=Path, default=ROOT / 'data/episodes')
    ap.add_argument('--prefix', default=None, help='only episode ids starting with this (e.g. 20261108)')
    ap.add_argument('--limit', type=int)
    ap.add_argument('--csv', type=Path, help='write per-episode rows here')
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    args = ap.parse_args()

    model, blob = load(args.model)
    model.to(args.device).eval()
    rows = episode_rows(args.data, args.prefix)
    if args.limit:
        rows = rows[:args.limit]
    print(f'model {args.model} (epoch {blob["epoch"]})  episodes {len(rows)}  device {args.device}')

    out, errs = [], []
    for r in rows:
        pred, true, id5_min, n = replay(model, blob, args.data, r['id'], args.device)
        err = np.abs(pred - true)
        errs.append(err)
        out.append({'id': r['id'], 'n': n, 'id5_min': id5_min,
                    **{f'true_{a}': true[i] for i, a in enumerate(AXES)},
                    **{f'pred_{a}': pred[i] for i, a in enumerate(AXES)},
                    **{f'abs_{a}': err[i] for i, a in enumerate(AXES)}})
        print(f'{r["id"]}  n={n:2d}  ID1 true {true[I1]:+6.0f} pred {pred[I1]:+6.0f}   '
              f'ID5 true {true[I5]:+6.0f} pred {pred[I5]:+6.0f}  ID5min {id5_min:5.0f}', flush=True)

    errs = np.array(errs)
    true1 = np.array([o['true_1'] for o in out])
    pred1 = np.array([o['pred_1'] for o in out])
    close = true1 >= 300
    print(f'\nnet MAE per axis  ' + '  '.join(f'{a} {errs[:, i].mean():5.1f}' for i, a in enumerate(AXES)))
    print(f'net bias per axis ' + '  '.join(f'{a} {(np.array([o[f"pred_{a}"] for o in out]) - np.array([o[f"true_{a}"] for o in out])).mean():+5.1f}' for a in AXES))
    if close.any():
        hit = (pred1[close] >= 470).mean()
        print(f'close episodes (true net ID1 >= 300): {close.sum()}/{len(out)}  '
              f'predicted >= 470: {hit * 100:.0f}%  mean pred {pred1[close].mean():+.0f} vs true {true1[close].mean():+.0f}')
    if args.csv:
        with open(args.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=list(out[0]))
            w.writeheader(); w.writerows(out)
        print(f'csv {args.csv}')


if __name__ == '__main__':
    main()
