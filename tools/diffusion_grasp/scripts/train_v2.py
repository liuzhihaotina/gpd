#!/usr/bin/env python3
"""Train and evaluate the v2 policy on data/episodes.

Split is by episode, never by window:
    holdout = episodes whose start u is outside --in-range (default 350-450 px).
              These are the only ones far from the two dense clusters, so they test
              whether lateral alignment (ID6) follows the block in the image.
    val     = --val random in-range episodes, used to pick the epoch.
    train   = the rest.
With --all, every episode is trained on for --epochs (use the best epoch of an eval
run); this is the model for the robot.

Outputs: per-step deltas of ID1..ID6 (ID1 +ve = close, -ve = open). There is no
separate close probability: how far to close is itself an ID1 delta, so the model
can learn to close small objects tighter and to stop when the read-back ID1 shows
the jaws are blocked (ID1 is also in the pose input).

Gate (printed, also in report.json): on holdout, the error of the episode's net
ID6 must be below the "predict the training mean" baseline. The linear law
ID6_final = 710 - 0.590 * u_start (pure_vision_grasp, 11 lateral episodes,
~6 pulse scatter) is shown as the reference a good model should approach.
Net ID1 (how far the episode closes) is reported the same way.

Augmentation: brightness/contrast/saturation only. No shift or crop: the block's
pixel position is what tells the policy where to move ID6.

Usage:
    python3 scripts/train_v2.py --out models/v2_eval                  # eval run
    python3 scripts/train_v2.py --out models/v2_all --all --epochs 60  # robot model
    python3 scripts/train_v2.py --out /tmp/smoke --limit 6 --epochs 1  # smoke test
"""
from __future__ import annotations

import argparse
import csv
import json
import random
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image

from policy_v2 import AXES, PolicyV2, image_uint8, normalise, pose_vector

ROOT = Path(__file__).resolve().parent.parent
ID6 = AXES.index('6')
ID1 = AXES.index('1')
LAW = (710.0, -0.590)


def load_episodes(data_dir, limit=None):
    rows = list(csv.DictReader(open(data_dir / 'index.csv')))
    if limit:
        rows = rows[:limit]
    episodes = []
    for r in rows:
        steps = [json.loads(l) for l in open(data_dir / r['id'] / 'steps.jsonl') if l.strip()]
        episodes.append({
            'id': r['id'],
            'u0': float(r['start_u']) if r['start_u'] else None,
            'images': np.stack([image_uint8(Image.open(data_dir / r['id'] / 'frames' / s['frame'])) for s in steps]),
            'poses': np.stack([pose_vector(s['axes']) for s in steps]),
            'deltas': np.array([[s['delta'][k] for k in AXES] for s in steps], dtype=np.float32),
            'id6_start': float(steps[0]['axes']['6']),
        })
    return episodes


def split(episodes, in_range, n_val, seed, use_all):
    if use_all:
        return episodes, [], []
    lo, hi = in_range
    # episodes without a HOME detection (manual, no --prompt: 87 of 214 on 2026-11-05) have
    # no u0; they used to land in the holdout and were never trained on in an eval run.
    # They now go to the random train/val pool; holdout = detected u0 outside the range.
    holdout = [e for e in episodes if e['u0'] is not None and not lo <= e['u0'] < hi]
    inside = [e for e in episodes if e not in holdout]
    random.Random(seed).shuffle(inside)
    n_val = min(n_val, len(inside) // 4)
    return inside[n_val:], inside[:n_val], holdout


class Windows(torch.utils.data.Dataset):
    def __init__(self, episodes, horizon, mean, std, augment):
        self.eps, self.h, self.mean, self.std, self.augment = episodes, horizon, mean, std, augment
        self.index = [(e, i) for e in range(len(episodes)) for i in range(len(episodes[e]['deltas']))]

    def __len__(self):
        return len(self.index)

    def __getitem__(self, k):
        e, i = self.index[k]
        ep = self.eps[e]
        n = len(ep['deltas'])
        d = np.zeros((self.h, len(AXES)), np.float32)
        m = np.zeros(self.h, np.float32)
        j = min(n, i + self.h)
        d[:j - i] = (ep['deltas'][i:j] - self.mean) / self.std
        m[:j - i] = 1
        img = torch.from_numpy(ep['images'][i])
        return img, torch.from_numpy(ep['poses'][i]), torch.from_numpy(d), torch.from_numpy(m)


def colour_jitter(x):
    """x: float batch in [0,1]. Per-sample brightness, contrast, saturation in 0.8-1.2."""
    b = x.shape[0]
    f = lambda: torch.empty(b, 1, 1, 1, device=x.device).uniform_(0.8, 1.2)
    x = x * f()
    mean = x.mean(dim=(1, 2, 3), keepdim=True)
    x = (x - mean) * f() + mean
    grey = x.mean(dim=1, keepdim=True)
    x = (x - grey) * f() + grey
    return x.clamp(0, 1)


def step_loss(model, batch, device, augment):
    img, pose, d, m = (t.to(device) for t in batch)
    x = img.float() / 255.0
    if augment:
        x = colour_jitter(x)
    x = normalise((x * 255.0))
    pd = model(x, pose)
    mse = (((pd - d) ** 2).mean(-1) * m).sum() / m.sum()
    return mse, mse.item()


@torch.no_grad()
def first_step(model, ep, mean, std, device):
    model.eval()
    x = normalise(torch.from_numpy(ep['images']).to(device))
    pd = model(x, torch.from_numpy(ep['poses']).to(device))
    return pd[:, 0].cpu().numpy() * std + mean


def evaluate(model, episodes, train_eps, mean, std, device):
    if not episodes:
        return None
    train_net6 = float(np.mean([e['deltas'][:, ID6].sum() for e in train_eps]))
    preds, trues, rows = [], [], []
    for ep in episodes:
        p = first_step(model, ep, mean, std, device)
        preds.append(p); trues.append(ep['deltas'])
        net_true = float(ep['deltas'][:, ID6].sum())
        law = None if ep['u0'] is None else LAW[0] + LAW[1] * ep['u0'] - ep['id6_start']
        rows.append({'id': ep['id'], 'u0': ep['u0'], 'net6_true': net_true,
                     'net6_model': float(p[:, ID6].sum()), 'net6_mean': train_net6,
                     'net6_law': law,
                     'net1_true': float(ep['deltas'][:, ID1].sum()), 'net1_model': float(p[:, ID1].sum())})
    P, T = np.concatenate(preds), np.concatenate(trues)
    rmse = {f'ID{k}': float(np.sqrt(((P[:, i] - T[:, i]) ** 2).mean())) for i, k in enumerate(AXES)}
    rmse_mean = {f'ID{k}': float(np.sqrt(((mean[i] - T[:, i]) ** 2).mean())) for i, k in enumerate(AXES)}
    mae = lambda key: float(np.mean([abs(r[key] - r['net6_true']) for r in rows if r[key] is not None]))
    return {'n_episodes': len(episodes), 'transition_rmse': rmse, 'transition_rmse_mean_baseline': rmse_mean,
            'net6_mae_model': mae('net6_model'), 'net6_mae_mean': mae('net6_mean'),
            'net6_mae_law': mae('net6_law'),
            'net1_mae_model': float(np.mean([abs(r['net1_model'] - r['net1_true']) for r in rows])),
            'net1_mae_mean': float(np.mean([abs(float(np.mean([e['deltas'][:, ID1].sum() for e in train_eps])) - r['net1_true']) for r in rows])),
            'episodes': rows}


def init_imagenet(model):
    try:
        from torchvision.models import resnet18, ResNet18_Weights
    except ImportError:
        print('torchvision missing: encoder starts from random weights (fine for a smoke test only)')
        return False
    trunk = nn.Sequential(*list(resnet18(weights=ResNet18_Weights.IMAGENET1K_V1).children())[:-1])
    model.encoder.load_state_dict(trunk.state_dict(), strict=True)
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', type=Path, default=ROOT / 'data/episodes')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--epochs', type=int, default=150)
    ap.add_argument('--batch', type=int, default=64)
    ap.add_argument('--lr', type=float, default=1e-4)
    ap.add_argument('--horizon', type=int, default=4)
    ap.add_argument('--in-range', type=float, nargs=2, default=(350, 450))
    ap.add_argument('--val', type=int, default=8)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--limit', type=int)
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    args = ap.parse_args()
    torch.manual_seed(args.seed); np.random.seed(args.seed)

    t0 = time.time()
    episodes = load_episodes(args.data, args.limit)
    train_eps, val_eps, hold_eps = split(episodes, args.in_range, args.val, args.seed, args.all)
    all_d = np.concatenate([e['deltas'] for e in train_eps])
    mean, std = all_d.mean(0), np.maximum(all_d.std(0), 1.0)
    print(f'episodes train {len(train_eps)} val {len(val_eps)} holdout {len(hold_eps)}  '
          f'transitions {len(all_d)}  load {time.time() - t0:.0f}s  device {args.device}')

    model = PolicyV2(args.horizon)
    pretrained = init_imagenet(model)
    model.to(args.device)
    loader = torch.utils.data.DataLoader(Windows(train_eps, args.horizon, mean, std, True),
                                         batch_size=args.batch, shuffle=True, drop_last=False)
    val_loader = torch.utils.data.DataLoader(Windows(val_eps, args.horizon, mean, std, False),
                                             batch_size=args.batch) if val_eps else None
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)

    best = (float('inf'), None, -1)
    curve = []
    args.out.mkdir(parents=True, exist_ok=True)
    for epoch in range(1, args.epochs + 1):
        model.train()
        tl = []
        for b in loader:
            loss, mse = step_loss(model, b, args.device, True)
            opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 10.0)
            opt.step()
            tl.append(mse)
        sched.step()
        row = {'epoch': epoch, 'train': float(np.mean(tl))}
        if val_loader and (epoch % 5 == 0 or epoch == args.epochs):
            model.eval()
            with torch.no_grad():
                vl = [step_loss(model, b, args.device, False) for b in val_loader]
            row['val'] = float(np.mean([v[1] for v in vl]))
            if row['val'] < best[0]:
                best = (row['val'], {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}, epoch)
        curve.append(row)
        print(json.dumps(row), flush=True)
    if best[1] is not None and not args.all:
        model.load_state_dict(best[1])
    chosen_epoch = best[2] if not args.all else args.epochs

    report = {'chosen_epoch': chosen_epoch, 'pretrained': pretrained, 'args': {k: str(v) for k, v in vars(args).items()},
              'val': evaluate(model, val_eps, train_eps, mean, std, args.device),
              'holdout': evaluate(model, hold_eps, train_eps, mean, std, args.device),
              'curve': curve}
    h = report['holdout']
    if h:
        report['gate_pass'] = h['net6_mae_model'] < h['net6_mae_mean']
        print(f"\nholdout net ID6 MAE: model {h['net6_mae_model']:.1f}  mean {h['net6_mae_mean']:.1f}  "
              f"law {h['net6_mae_law']:.1f}  -> gate {'PASS' if report['gate_pass'] else 'FAIL'}")
        for r in h['episodes']:
            u0 = '  none' if r['u0'] is None else f"{r['u0']:6.1f}"
            law = '  none' if r['net6_law'] is None else f"{r['net6_law']:+5.0f}"
            print(f"  u0={u0} ID6 true {r['net6_true']:+5.0f} model {r['net6_model']:+5.0f} "
                  f"law {law}  ID1 true {r['net1_true']:+5.0f} model {r['net1_model']:+5.0f}")
        print(f"holdout net ID1 MAE: model {h['net1_mae_model']:.1f}  mean {h['net1_mae_mean']:.1f}")
    for name in ('val', 'holdout'):
        if report[name]:
            print(f"{name} transition RMSE model {{{', '.join(f'{k} {v:.1f}' for k, v in report[name]['transition_rmse'].items())}}}")
            print(f"{name} transition RMSE mean  {{{', '.join(f'{k} {v:.1f}' for k, v in report[name]['transition_rmse_mean_baseline'].items())}}}")

    torch.save({'state_dict': model.state_dict(), 'horizon': args.horizon, 'axes': AXES,
                'delta_mean': mean.tolist(), 'delta_std': std.tolist(), 'epoch': chosen_epoch,
                'train_ids': [e['id'] for e in train_eps], 'val_ids': [e['id'] for e in val_eps],
                'holdout_ids': [e['id'] for e in hold_eps]}, args.out / 'model.pth')
    (args.out / 'report.json').write_text(json.dumps(report, indent=1, ensure_ascii=False))
    print(f'saved {args.out}/model.pth  total {time.time() - t0:.0f}s')


if __name__ == '__main__':
    main()
