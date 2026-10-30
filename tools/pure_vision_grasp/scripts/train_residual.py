#!/usr/bin/env python3
"""Train a policy that predicts "how far am I still from the grasp pose".

Companion to ``residual_dataset.py``.  The model outputs four remaining distances
(pulse / 100) plus a close logit, and the executor walks 40 % of the remaining
distance each step, so errors cannot accumulate the way they did with the
delta-labelled policy (16 steps asked for -92 pulse of depth, the demo needed
-141, and the arm stopped 57 pulse short of the block without closing).

Two checks matter more than any average error:

1. **End-of-episode residual.**  On the last recorded frame the prediction must be
   near zero on every axis; otherwise the policy will never ask to close.
2. **Shift sensitivity.**  Moving the image 20 px sideways must change the lateral
   prediction by about 20 / 1.56 ~ 13 pulse.  The previous CNN changed it by 0.02,
   i.e. it was blind to where the block was, and flew over it on the arm.

Usage
-----
    python3 scripts/train_residual.py --model cnn --out data/res_cnn_v1
    python3 scripts/train_residual.py --model cnn --pose --shift 8 --out data/res_cnn_v2
    python3 scripts/train_residual.py --model mlp --train-pos 1,2 --val-pos 3
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

sys.path.insert(0, str(Path(__file__).resolve().parent))
from residual_dataset import AXES, build, position_of        # noqa: E402
from train_cnn_policy import ImagePolicy, augment, patience_curve_svg  # noqa: E402

SHIFT_PX = 20          # sensitivity probe: sideways move of the whole frame
PX_PER_PULSE = 1.56    # A1 single-axis probe, ID6 -> u


class ScalarPolicy(nn.Module):
    """Pose/scalar-only baseline: no image, keeps the comparison honest."""

    def __init__(self, dim, hidden=64):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(dim, hidden), nn.ReLU(),
                                 nn.Linear(hidden, hidden), nn.ReLU(),
                                 nn.Linear(hidden, 5))

    def forward(self, scalars):
        return self.net(scalars)


def metrics(model, images, scalars, targets, closes, episodes, cnn,
            absolute=False, poses=None):
    model.eval()
    def forward(img, sc):
        with torch.no_grad():
            out = model(torch.from_numpy(img).float(),
                        torch.from_numpy(sc).float()) if cnn else \
                  model(torch.from_numpy(sc).float())
        return out.numpy()
    pred = forward(images.astype(np.float32) / 255.0, scalars)
    if absolute:
        # rebuild "remaining" from the predicted grasp pose and the current pose
        cur = poses[:len(pred)]
        true_pulse = (targets * 1000 - cur)
        pred_pulse = (pred[:, :4] * 1000 - cur)
    else:
        true_pulse, pred_pulse = targets * 100, pred[:, :4] * 100
    if getattr(model, 'calib', None):
        cal = np.asarray(model.calib, np.float32)
        pred_pulse = pred_pulse * cal[:, 0] + cal[:, 1]

    per_axis, signed = {}, 0
    for i, axis in enumerate(AXES):
        mask = np.abs(true_pulse[:, i]) >= 10          # frames that still need work
        agree = (np.sign(pred_pulse[mask, i]) == np.sign(true_pulse[mask, i])).sum()
        per_axis[axis] = {'n': int(mask.sum()), 'correct': int(agree),
                          'sign_acc': round(float(agree / mask.sum()), 3) if mask.sum() else 0.0,
                          'mae': round(float(np.abs(pred_pulse[mask, i] - true_pulse[mask, i]).mean()), 2) if mask.sum() else 0.0}
        signed += int(mask.sum())
    # residual on the last frame of every validation episode
    end_res = {}
    for i, axis in enumerate(AXES):
        vals = [abs(pred_pulse[j, i]) for j in range(len(episodes))
                if j + 1 == len(episodes) or episodes[j] != episodes[j + 1]]
        end_res[axis] = round(float(np.mean(vals)), 1) if vals else None
    close_acc = float(((pred[:, 4] > 0) == (closes > 0.5)).mean())
    total = sum(v['correct'] for v in per_axis.values())
    return {'sign_accuracy': round(total / signed, 3) if signed else 0.0,
            'signed_samples': signed, 'per_axis': per_axis,
            'end_residual': end_res, 'close_accuracy': round(close_acc, 3)}


def shift_sensitivity(model, images, scalars, cnn):
    """How much does the lateral prediction move when the frame moves 20 px?"""
    if not cnn or len(images) == 0:
        return None
    take = images[:64].astype(np.float32) / 255.0
    base = model(torch.from_numpy(take).float(),
                 torch.from_numpy(scalars[:64]).float())
    base = base.detach().numpy()
    out = {}
    for axis_index, axis in ((0, '3'), (3, '6')):
        deltas = []
        for direction in (-1, 1):
            moved = np.roll(take, direction * SHIFT_PX, axis=3)
            with torch.no_grad():
                pred = model(torch.from_numpy(np.ascontiguousarray(moved)).float(),
                             torch.from_numpy(scalars[:64]).float()).numpy()
            deltas.append(float(np.abs(pred[:, axis_index] - base[:, axis_index]).mean() * 100))
        out[axis] = {'mean_shift_pulse': round(float(np.mean(deltas)), 2),
                     'expected_pulse': round(SHIFT_PX / PX_PER_PULSE, 1)}
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dataset', default='data/抓取红木块序列集合')
    parser.add_argument('--cache')
    parser.add_argument('--out', default='data/res_cnn_v1')
    parser.add_argument('--model', choices=('cnn', 'mlp'), default='cnn')
    parser.add_argument('--pose', action='store_true', help='把当前位形也作为输入')
    parser.add_argument('--shift', type=int, default=8, help='平移增强幅度（像素）')
    parser.add_argument('--no-occlude', action='store_true')
    parser.add_argument('--epochs', type=int, default=300)
    parser.add_argument('--lr', type=float, default=1e-3)
    parser.add_argument('--batch', type=int, default=32)
    parser.add_argument('--width', type=int, default=8)
    parser.add_argument('--val', type=int, default=5)
    parser.add_argument('--train-pos')
    parser.add_argument('--val-pos')
    parser.add_argument('--absolute', action='store_true',
                        help='标签是抓取位绝对值（需要配合对应的缓存）')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args(argv)

    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)

    if args.cache and Path(args.cache).exists():
        blob = np.load(args.cache, allow_pickle=True)
        images, scalars, targets = blob['images'], blob['scalars'], blob['targets']
        closes, episodes, poses = blob['closes'], [str(x) for x in blob['episodes']], blob['poses']
        absolute = bool(blob['absolute']) if 'absolute' in blob else False
    else:
        abs_flag = getattr(args, 'absolute', False)
        images, scalars, targets, closes, episodes, poses = build(args.dataset, absolute=abs_flag)
        absolute = abs_flag
    if args.pose:
        scalars = np.concatenate([scalars, poses / 1000.0], axis=1)
    positions = np.array([position_of(e) for e in episodes])

    if args.train_pos and args.val_pos:
        tr = np.isin(positions, [int(p) for p in args.train_pos.split(',')])
        va = np.isin(positions, [int(p) for p in args.val_pos.split(',')])
        split = f'位置{args.train_pos} 训练 → 位置{args.val_pos} 验证'
    else:
        unique = sorted(set(episodes))
        rng.shuffle(unique)
        held = set(unique[:args.val])
        va = np.array([e in held for e in episodes]); tr = ~va
        split = f'按集切分：验证 {len(held)} 集'
    print(f'{split}：训练 {int(tr.sum())} / 验证 {int(va.sum())}')
    print(f'close 样本占训练 {closes[tr].mean() * 100:.0f}%')

    cnn = args.model == 'cnn'
    model = ImagePolicy(scalars=scalars.shape[1], width=args.width) if cnn \
        else ScalarPolicy(scalars.shape[1])
    optimiser = torch.optim.Adam(model.parameters(), lr=args.lr)
    huber, bce = nn.HuberLoss(), nn.BCEWithLogitsLoss()
    n, curve, best = int(tr.sum()), [], None
    tr_idx = np.where(tr)[0]
    for epoch in range(1, args.epochs + 1):
        model.train()
        order = rng.permutation(tr_idx)
        for start in range(0, n, args.batch):
            batch = order[start:start + args.batch]
            sc = torch.from_numpy(scalars[batch])
            y = torch.from_numpy(targets[batch])
            c = torch.from_numpy(closes[batch])
            if cnn:
                imgs = images[batch] if args.shift == 0 else \
                    (augment(images[batch], rng, shift=args.shift,
                             occlude=not args.no_occlude) * 255).astype(np.uint8)
                out = model(torch.from_numpy(np.ascontiguousarray(imgs, np.float32) / 255.0), sc)
            else:
                out = model(sc)
            loss = huber(out[:, :4], y) + 0.3 * bce(out[:, 4], c)
            optimiser.zero_grad(); loss.backward(); optimiser.step()
        if epoch % 10 == 0 or epoch == args.epochs:
            m = metrics(model, images[va], scalars[va], targets[va], closes[va],
                        [e for e, keep in zip(episodes, va) if keep], cnn,
                        absolute=absolute, poses=poses[va])
            curve.append((epoch, m['sign_accuracy']))
            print(f'  epoch {epoch:4d} loss {loss.item():.4f} 判对 {m["sign_accuracy"]:.3f} '
                  f'闭合 {m["close_accuracy"]:.3f} 末帧剩余 {m["end_residual"]}')
            score = m['sign_accuracy'] + 0.3 * m['close_accuracy'] - \
                    sum(abs(v or 0) for v in m['end_residual'].values()) / 2000
            if best is None or score > best[0]:
                best = (score, {k: v.clone() for k, v in model.state_dict().items()})

    model.load_state_dict(best[1])

    # ---- per-axis calibration -------------------------------------------------
    # The network regresses the remaining distance but compresses it: measured
    # 2026-10-30, true depth residual -137 pulse came back as -46, and -46 as -11.
    # Closed loop that becomes 13 % progress per step, and the "arrived" rule then
    # fires while still ~50 pulse above the block.  Fit y = a*pred + b per axis on
    # the training split and store the correction with the checkpoint.
    model.eval()
    train_eps = [e for e, keep in zip(episodes, tr) if keep]
    with torch.no_grad():
        if cnn:
            raw = model(torch.from_numpy(np.ascontiguousarray(images[tr], np.float32) / 255.0),
                        torch.from_numpy(scalars[tr])).numpy()
        else:
            raw = model(torch.from_numpy(scalars[tr])).numpy()
    calib = []
    for i, axis in enumerate(AXES):
        x = raw[:, i] * 100
        y = targets[tr][:, i] * 100
        design = np.stack([x, np.ones_like(x)], axis=1)
        (a, b), *_ = np.linalg.lstsq(design, y, rcond=None)
        calib.append([round(float(a), 3), round(float(b), 2)])
        print(f'  标定 ID{axis}: 真实 = {a:.2f}×预测 + {b:+.1f}')
    model.calib = calib
    final = metrics(model, images[va], scalars[va], targets[va], closes[va],
                    [e for e, keep in zip(episodes, va) if keep], cnn,
                    absolute=absolute, poses=poses[va])
    final['shift_sensitivity'] = shift_sensitivity(model, images[va], scalars[va], cnn)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    payload = {'kind': 'cnn' if cnn else 'mlp', 'mode': 'residual',
               'calib': model.calib,
               'state_dict': model.state_dict(), 'width': args.width,
               'pose': bool(args.pose), 'gain': 0.4,
               'target_mode': 'absolute' if absolute else 'residual', 'tol': {'3': 10, '4': 12, '5': 15, '6': 10},
               'args': vars(args)}
    if cnn:
        payload.update({'crop_top': 100, 'size': (75, 160), 'scalar_dim': int(scalars.shape[1])})
    torch.save(payload, out / 'model.pt')
    (out / 'report.json').write_text(json.dumps({
        'kind': 'residual-' + args.model, 'episodes': len(set(episodes)),
        'samples': len(targets), 'split': split, 'train': metrics(
            model, images[tr], scalars[tr], targets[tr], closes[tr],
            [e for e, keep in zip(episodes, tr) if keep], cnn,
            absolute=absolute, poses=poses[tr]), 'val': final},
        ensure_ascii=False, indent=1))
    patience_curve_svg(curve, out / 'curve.svg')
    print('\n最终验证：')
    print(json.dumps(final, ensure_ascii=False, indent=1))
    print(f'模型写入 {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
