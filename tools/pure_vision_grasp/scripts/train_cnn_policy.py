#!/usr/bin/env python3
"""Train the image-observation policy (plan C) and compare it with the scalar MLP.

Same action space as ``train_bc.py`` (d3, d4, d5, d6 / 100 plus a close target) so
the execution layer does not change.  Only the observation differs:

    image   : 2 x 75 x 160 (grayscale + red channel of the wrist frame)
    scalars : step/40, previous action d3..d6 / 100

Why bother: on 2026-10-30 the scalar policy, asked to grasp a block placed 4 cm to
the left of a trained position, produced an action that was simultaneously too
deep and too far forward -- it dragged the block and pushed into the table.  The
six scalars it sees (u, y_top, w, du, dv, s) each drift with pose, background and
lighting, so a new placement lands outside the three clusters it memorised.  The
frame keeps that geometry intact.

Metrics (episode-grouped, plus leave-one-position-out in ``--train-pos/--val-pos``):
    * per-axis sign accuracy and MAE in pulse
    * close accuracy
    * endpoint drift = sum of predicted deltas vs sum of demonstrated deltas

Usage
-----
    python3 scripts/train_cnn_policy.py --out data/cnn_v1
    python3 scripts/train_cnn_policy.py --train-pos 1,2 --val-pos 3 --out /tmp/cnn_cv
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

sys.path.insert(0, str(Path(__file__).resolve().parent))
from img_dataset import build, CROP_TOP, OUT_H, OUT_W  # noqa: E402

AXES = ('3', '4', '5', '6')


# --------------------------------------------------------------------------- data

def position_of(path):
    found = re.search(r'位置(\d)', str(path))
    return int(found.group(1)) if found else 0


def augment(images, rng, shift=8, bright=0.2, occlude=True):
    """Shift, brightness/contrast and occlusion.  No horizontal flip: mirroring
    would turn "block on the left" into "block on the right"."""
    out = images.astype(np.float32) / 255.0
    if shift:
        dy, dx = rng.integers(-shift, shift + 1, size=2)
        out = np.roll(np.roll(out, dy, axis=2), dx, axis=3)
    if bright:
        gain = 1.0 + rng.uniform(-bright, bright, size=(out.shape[0], 1, 1, 1))
        bias = rng.uniform(-bright, bright, size=(out.shape[0], 1, 1, 1))
        out = np.clip(out * gain + bias, 0.0, 1.0)
    if occlude:
        for i in range(out.shape[0]):
            if rng.random() < 0.3:
                h = rng.integers(6, 24)
                w = rng.integers(10, 40)
                y = rng.integers(0, OUT_H - h)
                x = rng.integers(0, OUT_W - w)
                out[i, :, y:y + h, x:x + w] = rng.uniform(0.2, 0.9)
    return out


# -------------------------------------------------------------------------- model

class ImagePolicy(nn.Module):
    """Wrist frame -> per-axis delta + close logit.

    The first version pooled the feature map globally, which *deletes* the only
    thing that matters here: where the block sits in the frame.  Measured
    2026-10-30: shifting the image by 20 px or replacing it with gray left the
    lateral predictions bit-identical, and on the arm the policy flew over the
    block.  So the head now keeps spatial information twice: a global vector for
    "what is there" and a soft-argmax over a 1-channel heat map for "where".
    """

    def __init__(self, scalars=5, width=8):
        super().__init__()
        def block(cin, cout, k, s):
            return nn.Sequential(nn.Conv2d(cin, cout, k, s, k // 2), nn.ReLU())
        self.trunk = nn.Sequential(
            block(2, width, 5, 2),
            block(width, width * 2, 3, 2),
            block(width * 2, width * 4, 3, 2),
        )
        self.heat = nn.Conv2d(width * 4, 1, 1)
        self.head = nn.Sequential(
            nn.Linear(width * 4 + 2 + scalars, 64), nn.ReLU(), nn.Linear(64, 5))

    def forward(self, image, scalars):
        features = self.trunk(image)                      # B, C, H, W
        b, c, h, w = features.shape
        heat = self.heat(features).view(b, -1)
        prob = torch.softmax(heat, dim=1)
        ys = torch.arange(h, dtype=prob.dtype, device=prob.device).repeat_interleave(w)
        xs = torch.arange(w, dtype=prob.dtype, device=prob.device).repeat(h)
        where = torch.stack([(prob * xs).sum(1) / max(w - 1, 1) * 2 - 1,
                             (prob * ys).sum(1) / max(h - 1, 1) * 2 - 1], dim=1)
        global_feature = features.mean(dim=(2, 3))
        return self.head(torch.cat([global_feature, where, scalars], dim=1))


# ---------------------------------------------------------------------- evaluation

def evaluate(model, images, scalars, actions, episodes, device='cpu'):
    model.eval()
    with torch.no_grad():
        pred = model(torch.from_numpy(np.ascontiguousarray(images, dtype=np.float32) / 255.0).to(device),
                     torch.from_numpy(scalars).to(device)).cpu().numpy()
    pred_ax, true_ax = pred[:, :4], actions[:, :4]
    per_axis, signed = {}, 0
    for i, axis in enumerate(AXES):
        mask = np.abs(true_ax[:, i]) > 0.05          # only steps that ask to move
        if mask.sum():
            agree = (np.sign(pred_ax[mask, i]) == np.sign(true_ax[mask, i])).sum()
            per_axis[axis] = {'n': int(mask.sum()), 'correct': int(agree),
                              'sign_acc': round(float(agree / mask.sum()), 3),
                              'mae': round(float(np.abs(pred_ax[mask, i] - true_ax[mask, i]).mean() * 100), 2)}
            signed += int(mask.sum())
        else:
            per_axis[axis] = {'n': 0}
    close_mask = actions[:, 4] < 0.5
    close_acc = float(((pred[close_mask, 4] > 0.5) == (actions[close_mask, 4] > 0.5)).mean()) if close_mask.sum() else 0.0

    drift = {}
    for i, axis in enumerate(AXES):
        errs = []
        for ep in sorted(set(episodes)):
            m = np.array([e == ep for e in episodes])
            errs.append(abs(pred_ax[m, i].sum() * 100 - true_ax[m, i].sum() * 100))
        drift[axis] = round(float(np.mean(errs)), 1) if errs else 0.0
    total_correct = sum(v.get('correct', 0) for v in per_axis.values())
    return {'sign_accuracy': round(total_correct / signed, 3) if signed else 0.0,
            'signed_samples': signed,
            'per_axis': per_axis,
            'close_accuracy': round(close_acc, 3),
            'endpoint_drift': drift}


def patience_curve_svg(points, out):
    if not points:
        return
    w, h, pad = 420, 180, 32
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    xmax = max(xs) or 1
    path = ' '.join(f'{"M" if i == 0 else "L"} {pad + (x - 0) / xmax * (w - 2 * pad):.1f} '
                    f'{h - pad - y * (h - 2 * pad):.1f}' for i, (x, y) in enumerate(zip(xs, ys)))
    out.write_text(f'''<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}">
<rect width="100%" height="100%" fill="#fff"/>
<line x1="{pad}" y1="{h-pad}" x2="{w-pad}" y2="{h-pad}" stroke="#888"/>
<line x1="{pad}" y1="{pad}" x2="{pad}" y2="{h-pad}" stroke="#888"/>
<path d="{path}" fill="none" stroke="#1f6feb" stroke-width="2"/>
<text x="{pad}" y="{pad-8}" font-size="11" fill="#333">验证集方向判对率 vs epoch</text>
</svg>''')


# --------------------------------------------------------------------------- main

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dataset', default='data/抓取红木块序列集合')
    parser.add_argument('--cache', help='npz from img_dataset.py (built if absent)')
    parser.add_argument('--out', default='data/cnn_v1')
    parser.add_argument('--epochs', type=int, default=300)
    parser.add_argument('--lr', type=float, default=1e-3)
    parser.add_argument('--batch', type=int, default=32)
    parser.add_argument('--width', type=int, default=8)
    parser.add_argument('--val', type=int, default=5, help='hold out this many episodes')
    parser.add_argument('--train-pos', help='e.g. 1,2')
    parser.add_argument('--val-pos', help='e.g. 3 (leave-one-position-out)')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--no-step', action='store_true',
                        help='去掉 step 标量，逼网络从图像判断进度')
    parser.add_argument('--shift', type=int, default=8,
                        help='平移增强幅度（像素，160 宽图）。块宽约 13 px，'
                             '增强到 8 就等于教网络对横向位置不变——正好抹掉信号')
    parser.add_argument('--no-occlude', action='store_true')
    parser.add_argument('--pose', action='store_true',
                        help='把当前位形 (3,4,5,6)/1000 也喂给标量分支。'
                             '图像说明几何，位形说明进度——没有位形时 CNN 无法区分'
                             '「ID5=596 还在高空」和「ID5=512 快到」，于是把每步深度'
                             '算成平均值，实测停在 512（示范 455）。')
    parser.add_argument('--full', action='store_true',
                        help='--pose + shift=0：图像读横向，位形读深度，'
                             '不平移增强（平移=教网络忽略横向）')
    parser.add_argument('--no-augment', action='store_true')
    args = parser.parse_args(argv)

    if args.full:
        args.pose = True
        args.shift = 0
        print('--full 模式：启用 pose、关闭平移增强')

    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)

    if args.cache and Path(args.cache).exists():
        data = np.load(args.cache, allow_pickle=True)
        images, scalars, actions = data['images'], data['scalars'], data['actions']
        episodes = [str(x) for x in data['episodes']]
        poses = data['poses'] if 'poses' in data else np.zeros((len(images), 4), np.float32)
    else:
        images, scalars, actions, episodes, skipped, poses = build(args.dataset)
        print(f'构建数据集：{len(images)} 样本，缺图跳过 {skipped}')
    if args.no_step:
        # Without the step counter the network cannot memorise "at step 4 move +12";
        # it has to read the block position off the image.  Measured 2026-10-30:
        # a gray image and the real image gave identical lateral predictions,
        # i.e. the image branch was dead weight.
        scalars = scalars[:, 1:]
    if args.pose:
        scalars = np.concatenate([scalars, poses / 1000.0], axis=1)
    positions = np.array([position_of(e) for e in episodes])

    if args.train_pos and args.val_pos:
        train_set = set(int(p) for p in args.train_pos.split(','))
        val_set = set(int(p) for p in args.val_pos.split(','))
        train_mask = np.isin(positions, list(train_set))
        val_mask = np.isin(positions, list(val_set))
        split = f'位置{args.train_pos} 训练 → 位置{args.val_pos} 验证'
    else:
        unique = sorted(set(episodes))
        rng.shuffle(unique)
        held = set(unique[:args.val])
        val_mask = np.array([e in held for e in episodes])
        train_mask = ~val_mask
        split = f'按集切分：训练 {len(unique) - len(held)} 集 / 验证 {len(held)} 集'
    print(f'{split}：训练 {int(train_mask.sum())} / 验证 {int(val_mask.sum())} 样本')

    tr_img, tr_sc, tr_act = images[train_mask], scalars[train_mask], actions[train_mask]
    va_img, va_sc, va_act = images[val_mask], scalars[val_mask], actions[val_mask]
    va_eps = [e for e, keep in zip(episodes, val_mask) if keep]

    model = ImagePolicy(scalars=scalars.shape[1], width=args.width)
    params = sum(p.numel() for p in model.parameters())
    optimiser = torch.optim.Adam(model.parameters(), lr=args.lr)
    mse, bce = nn.MSELoss(), nn.BCEWithLogitsLoss()
    curve, best = [], None
    n = len(tr_img)
    for epoch in range(1, args.epochs + 1):
        model.train()
        order = rng.permutation(n)
        for start in range(0, n, args.batch):
            idx = order[start:start + args.batch]
            batch_img = tr_img[idx] if args.no_augment else \
                (augment(tr_img[idx], rng, shift=args.shift,
                         occlude=not args.no_occlude) * 255).astype(np.uint8)
            x = torch.from_numpy(np.ascontiguousarray(batch_img, dtype=np.float32) / 255.0)
            s = torch.from_numpy(tr_sc[idx])
            y = torch.from_numpy(tr_act[idx])
            out = model(x, s)
            loss = mse(out[:, :4], y[:, :4]) + 0.3 * bce(out[:, 4], y[:, 4])
            optimiser.zero_grad()
            loss.backward()
            optimiser.step()
        if epoch % 10 == 0 or epoch == args.epochs:
            metrics = evaluate(model, va_img, va_sc, va_act, va_eps)
            curve.append((epoch, metrics['sign_accuracy']))
            print(f'  epoch {epoch:4d}  loss {loss.item():.4f}  验证判对 {metrics["sign_accuracy"]:.3f}  '
                  f'闭合 {metrics["close_accuracy"]:.3f}')
            score = metrics['sign_accuracy'] + 0.2 * metrics['close_accuracy']
            if best is None or score > best[0]:
                best = (score, {k: v.clone() for k, v in model.state_dict().items()}, metrics)
    model.load_state_dict(best[1])
    final = evaluate(model, va_img, va_sc, va_act, va_eps)
    train_metrics = evaluate(model, tr_img[:400], tr_sc[:400], tr_act[:400],
                             [e for e, keep in zip(episodes, train_mask) if keep][:400])
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    torch.save({'kind': 'cnn', 'state_dict': model.state_dict(), 'width': args.width,
                'crop_top': CROP_TOP, 'size': (OUT_H, OUT_W),
                'obs': 'image(2x75x160)+scalars(%d)' % scalars.shape[1],
                'pose': bool(args.pose), 'no_step': bool(args.no_step),
                'args': vars(args)}, out / 'model.pt')
    (out / 'report.json').write_text(json.dumps({
        'kind': 'cnn', 'episodes': len(set(episodes)), 'samples': len(images),
        'params': params, 'split': split, 'epochs': args.epochs,
        'train': train_metrics, 'val': final,
    }, ensure_ascii=False, indent=1))
    patience_curve_svg(curve, out / 'curve.svg')
    print(f'\n参数 {params}  最终验证:')
    print(json.dumps(final, ensure_ascii=False))
    print(f'模型写入 {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
