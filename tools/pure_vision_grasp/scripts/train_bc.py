#!/usr/bin/env python3
"""Behaviour cloning on the collected grasp episodes (CPU, torch only).

Data shape
----------
Each episode is a pose-level trajectory: 11 snapshots -> 10 transitions of
``(obs, action, realised, next_obs)``.  The observation is the 11-dim vector from
``load_dataset.obs_vector``; the action is the per-axis pulse delta of that
segment, plus whether the gripper closes at the end.

What it predicts
----------------
A 5-dim vector: ΔID3, ΔID4, ΔID5, ΔID6 (divided by 100) and a close flag (0/1).
Regression rather than classification, because with ~400 transitions and only
three or four axes ever used, a discrete action set would have most classes empty.

Why grouped split
-----------------
Splitting by transition would leak: consecutive transitions of one episode share
almost the same observation.  The split is by **episode**, the last N held out.

Outputs
-------
    model.pt          torch state dict + normalisation stats
    report.json       per-axis sign accuracy, MAE, baselines, learning curve
    curve.svg         learning curve, hand-written SVG (matplotlib is broken here)

Usage
-----
    python3 scripts/train_bc.py <session_dir> [--epochs 400] [--val 5]
"""
from __future__ import annotations

import argparse
import json
import random
import sys
import time
from pathlib import Path

import torch
import torch.nn as nn

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from load_dataset import action_vector, load_episode  # noqa: E402

AXES = ('2', '3', '4', '5', '6')
OBS_DIM = 11
OUT_DIM = None      # 动作轴数 + 1（闭合）；旧 checkpoint 是 4+1，ID2 加入后是 5+1
SIGN_TOL = 10.0        # 只有真实增量 ≥10 pulse 的动作才算进「方向判对率」
DELTA_SCALE = 100.0


def episodes_by_position(manifest_path, positions):
    """Episode dirs for the given positions, from the cross-position manifest.

    This is what makes a *leave-one-position-out* test possible: the model cannot
    fall back on "pose -> the one memorised sequence", because the held-out
    position has a different sequence entirely.
    """
    root = Path(manifest_path).parent
    manifest = json.loads(Path(manifest_path).read_text())
    wanted = {int(p) for p in positions}
    return [root / entry['path'] for entry in manifest['episodes']
            if entry['position'] in wanted
            and entry['bucket'] == 'episodes'
            and entry.get('success')]


def episode_dirs(session_dir):
    session = Path(session_dir)
    manifest = json.loads((session / 'manifest.json').read_text())
    return [session / entry['path'] for entry in manifest['episodes']
            if entry['bucket'] == 'episodes']


NAMES = {'u': 0, 'y_top': 1, 'w': 2, 'du': 3, 'dv': 4, 's': 5}


def transform(obs, step, *, drop_step=False, image_only=False,
              with_prev_action=False, relative=False, obs_keys=None):
    """One place that decides what the policy sees; used by training and by drift."""
    obs = list(obs)
    if drop_step:
        obs = obs[:-1]
    if image_only:
        obs = obs[:6]
    if relative:
        obs = [obs[3], obs[4], obs[2], obs[5]]
    if obs_keys:
        picked = [obs[NAMES[k]] for k in obs_keys if k in NAMES]
        picked += obs[6:10] if 'pose' in obs_keys else []
        picked += [obs[10]] if 'step' in obs_keys else []
        obs = picked
    if with_prev_action:
        obs = obs + action_vector(step.get('prev_action'))
    return obs


def build(dirs, drop_step=False, image_only=False, with_prev_action=False,
          relative=False, obs_keys=None):
    """Return X, Y, groups where Y = [Δ3, Δ4, Δ5, Δ6, close]."""
    rows = []
    for episode_id, path in enumerate(sorted(dirs)):
        episode = load_episode(path)
        if not episode['transitions']:
            continue
        for step in episode['transitions']:
            action = step['action'] or {}
            delta = [float(action.get(axis, 0)) / DELTA_SCALE for axis in AXES]
            close = 1.0 if '1' in action else 0.0
            obs = transform(step['obs'], step, drop_step=drop_step,
                            image_only=image_only, with_prev_action=with_prev_action,
                            relative=relative, obs_keys=obs_keys)
            rows.append((obs, delta + [close], episode_id))
    X = torch.tensor([row[0] for row in rows], dtype=torch.float32)
    global OBS_DIM
    OBS_DIM = X.shape[1]
    Y = torch.tensor([row[1] for row in rows], dtype=torch.float32)
    groups = torch.tensor([row[2] for row in rows])
    return X, Y, groups


class Policy(nn.Module):
    def __init__(self, hidden=64):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(OBS_DIM, hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.ReLU(),
            nn.Linear(hidden, OUT_DIM or (len(AXES) + 1)))

    def forward(self, x):
        return self.net(x)


def train_model(X, Y, epochs=400, seed=0, lr=1e-3, batch=32):
    torch.manual_seed(seed)
    model = Policy()
    opt = torch.optim.Adam(model.parameters(), lr=lr)
    loss_fn = nn.MSELoss()
    n = len(X)
    for epoch in range(epochs):
        perm = torch.randperm(n)
        for start in range(0, n, batch):
            index = perm[start:start + batch]
            opt.zero_grad()
            loss = loss_fn(model(X[index]), Y[index])
            loss.backward()
            opt.step()
    return model


def evaluate(model, X, Y):
    with torch.no_grad():
        pred = model(X)
    pred_delta = pred[:, :len(AXES)] * DELTA_SCALE
    true_delta = Y[:, :len(AXES)] * DELTA_SCALE
    per_axis = {}
    total_signed = total_correct = 0
    for i, axis in enumerate(AXES):
        mask = true_delta[:, i].abs() >= SIGN_TOL
        count = int(mask.sum())
        if count:
            correct = int((pred_delta[mask, i].sign() == true_delta[mask, i].sign()).sum())
        else:
            correct = 0
        per_axis[axis] = {'n': count, 'correct': correct,
                          'sign_acc': None if not count else round(correct / count, 3),
                          'mae': round(float((pred_delta[:, i] - true_delta[:, i]).abs().mean()), 2)}
        total_signed += count
        total_correct += correct
    close_pred = (pred[:, len(AXES)] > 0.5).float()
    close_acc = float((close_pred == Y[:, len(AXES)]).float().mean())
    return {'sign_accuracy': None if not total_signed else round(total_correct / total_signed, 3),
            'signed_samples': total_signed, 'per_axis': per_axis,
            'close_accuracy': round(close_acc, 3)}


def baseline(X, Y, X_val, Y_val):
    """Predict the training mean for every axis: the honest floor."""
    mean = Y.mean(dim=0).unsqueeze(0).expand(len(X_val), -1).clone()
    true_delta = Y_val[:, :len(AXES)] * DELTA_SCALE
    pred_delta = mean[:, :len(AXES)] * DELTA_SCALE
    signed = correct = 0
    for i in range(len(AXES)):
        mask = true_delta[:, i].abs() >= SIGN_TOL
        signed += int(mask.sum())
        correct += int((pred_delta[mask, i].sign() == true_delta[mask, i].sign()).sum())
    return {'sign_accuracy': None if not signed else round(correct / signed, 3),
            'signed_samples': signed}


def episode_drift(model, dirs, with_prev_action=False, relative=False, obs_keys=None):
    """Sum the policy's own deltas along each episode vs the demonstrated sum.

    A per-step MAE can look fine while the errors all point the same way; what
    actually decides a grasp is where the end effector ends up.  This is the
    open-loop drift you would get by blindly following the policy.
    """
    with torch.no_grad():
        per_axis = {axis: [] for axis in AXES}
        for path in dirs:
            episode = load_episode(path)
            if not episode['transitions']:
                continue
            rows = [transform(step['obs'], step,
                              with_prev_action=with_prev_action,
                              relative=relative, obs_keys=obs_keys)
                    for step in episode['transitions']]
            obs = torch.tensor(rows, dtype=torch.float32)
            pred = model(obs)[:, :len(AXES)] * DELTA_SCALE
            for i, axis in enumerate(AXES):
                true_sum = sum(float((step['action'] or {}).get(axis, 0))
                               for step in episode['transitions'])
                per_axis[axis].append(abs(float(pred[:, i].sum()) - true_sum))
    return {axis: round(sum(v) / len(v), 1) if v else None
            for axis, v in per_axis.items()}


def svg_curve(points, path):
    width, height, pad = 420, 260, 40
    xs = [p['train_episodes'] for p in points]
    ys = [p['sign_accuracy'] or 0 for p in points]
    x0, x1 = min(xs), max(xs)
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">',
             f'<rect width="{width}" height="{height}" fill="white"/>',
             f'<polyline fill="none" stroke="#888" stroke-width="1" '
             f'points="{pad},{height-pad} {width-pad},{height-pad}"/>',
             f'<polyline fill="none" stroke="#888" stroke-width="1" '
             f'points="{pad},{pad} {pad},{height-pad}"/>']
    coords = []
    for x, y in zip(xs, ys):
        px = pad + (x - x0) / max(1, (x1 - x0)) * (width - 2 * pad)
        py = height - pad - y * (height - 2 * pad)
        coords.append(f'{px:.1f},{py:.1f}')
        parts.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="3" fill="#c33"/>')
        parts.append(f'<text x="{px:.1f}" y="{py-8:.1f}" font-size="10" '
                     f'text-anchor="middle">{y:.2f}</text>')
    parts.append(f'<polyline fill="none" stroke="#c33" stroke-width="2" '
                 f'points="{" ".join(coords)}"/>')
    parts.append(f'<text x="{width/2}" y="{height-8}" font-size="11" text-anchor="middle">'
                 f'训练集集数 → 验证集方向判对率</text>')
    parts.append('</svg>')
    Path(path).write_text('\n'.join(parts))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('session_dir', nargs='?')
    parser.add_argument('--manifest', help='manifest_all.json（跨位置验证用）')
    parser.add_argument('--train-pos', help='训练用位置，如 1 或 1,2')
    parser.add_argument('--val-pos', help='验证用位置，如 2')
    parser.add_argument('--epochs', type=int, default=400)
    parser.add_argument('--val', type=int, default=5, help='hold out this many episodes')
    parser.add_argument('--out', default='data/bc_v1')
    parser.add_argument('--drop-step', action='store_true',
                        help='从观测里去掉 step/40（它把进度直接告诉模型）')
    parser.add_argument('--obs',
                        help='逗号分隔的观测特征子集：u,y_top,w,du,dv,s,pose,step')
    parser.add_argument('--relative-obs', action='store_true',
                        help='只用相对特征（du,dv,w,s），丢掉绝对 u/y_top 与位形')
    parser.add_argument('--prev-action', action='store_true',
                        help='把上一步动作并入观测（让策略知道「发了没执行」）')
    parser.add_argument('--image-only', action='store_true',
                        help='只用图像特征，去掉当前位形（否则动作可由「位形→固定目标」直接查出）')
    args = parser.parse_args(argv)

    cross = bool(args.train_pos and args.val_pos)
    positions_only = bool(args.train_pos) and not args.val_pos
    if cross:
        manifest = args.manifest or 'data/抓取红木块序列集合/manifest_all.json'
        train_dirs = episodes_by_position(manifest, args.train_pos.split(','))
        val_dirs = episodes_by_position(manifest, args.val_pos.split(','))
        if not train_dirs or not val_dirs:
            print(f'位置数据不足: 训练={len(train_dirs)} 验证={len(val_dirs)}')
            return 2
    elif positions_only:
        manifest = args.manifest or 'data/抓取红木块序列集合/manifest_all.json'
        dirs = episodes_by_position(manifest, args.train_pos.split(','))
        if len(dirs) < args.val + 3:
            print(f'位置 {args.train_pos} 只有 {len(dirs)} 集，至少要 {args.val + 3}')
            return 2
    else:
        if not args.session_dir:
            parser.error('要么给 session_dir，要么给 --train-pos/--val-pos')
        dirs = episode_dirs(args.session_dir)
    if not cross and len(dirs) < args.val + 3:
        print(f'只有 {len(dirs)} 集，至少要 {args.val + 3}')
        return 2
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()

    if cross:
        Xtr, Ytr, gtr = build(train_dirs, drop_step=args.drop_step, image_only=args.image_only,
                with_prev_action=args.prev_action,
                relative=args.relative_obs,
                obs_keys=(args.obs.split(',') if args.obs else None))
        Xva, Yva, gva = build(val_dirs, drop_step=args.drop_step, image_only=args.image_only,
                with_prev_action=args.prev_action,
                relative=args.relative_obs,
                obs_keys=(args.obs.split(',') if args.obs else None))
        X = torch.cat([Xtr, Xva]); Y = torch.cat([Ytr, Yva])
        off = int(gtr.max()) + 1 if len(gtr) else 0
        groups = torch.cat([gtr, gva + off])
        train_ids = sorted(set(gtr.tolist()))
        val_ids = sorted(set((gva + off).tolist()))
        tr = torch.zeros(len(X), dtype=torch.bool); tr[:len(Xtr)] = True
        va = ~tr
        print(f'跨位置：训练=位置{args.train_pos} {len(train_ids)} 集 {len(Xtr)} 转移 | '
              f'验证=位置{args.val_pos} {len(val_ids)} 集 {len(Xva)} 转移')
    else:
        X, Y, groups = build(dirs, drop_step=args.drop_step, image_only=args.image_only,
                with_prev_action=args.prev_action,
                relative=args.relative_obs,
                obs_keys=(args.obs.split(',') if args.obs else None))
        all_ids = sorted(set(groups.tolist()))
        val_ids = set(all_ids[-args.val:])
        train_ids = [i for i in all_ids if i not in val_ids]
        tr = torch.tensor([g in train_ids for g in groups.tolist()])
        va = torch.tensor([g in val_ids for g in groups.tolist()])
        tag = f'位置{args.train_pos} 合训' if positions_only else '单会话'
        print(f'{tag}：集数={len(all_ids)} 训练={len(train_ids)} 验证={len(val_ids)} '
              f'转移: 训练={int(tr.sum())} 验证={int(va.sum())}')

    model = train_model(X[tr], Y[tr], epochs=args.epochs)
    val_dirs = [d for i, d in zip(sorted(set(groups.tolist())),
                                  sorted(dirs)) if i in val_ids] if not cross else val_dirs
    train_metrics = evaluate(model, X[tr], Y[tr])
    val_metrics = evaluate(model, X[va], Y[va])
    floor = baseline(X[tr], Y[tr], X[va], Y[va])

    print('\n== 训练集 ==')
    print(json.dumps(train_metrics, ensure_ascii=False))
    print('== 验证集 ==')
    print(json.dumps(val_metrics, ensure_ascii=False))
    print('== 基线（恒预测训练均值）==')
    print(json.dumps(floor, ensure_ascii=False))
    drift = episode_drift(model, val_dirs, with_prev_action=args.prev_action,
                          relative=args.relative_obs,
                          obs_keys=(args.obs.split(',') if args.obs else None))
    print('== 验证集终点漂移（累加策略输出 vs 示范总和，pulse）==')
    print(json.dumps(drift, ensure_ascii=False))

    print('\n学习曲线（验证集方向判对率）')
    curve = []
    sizes = (5, 10, len(train_ids)) if not cross else (5, 10, 15, len(train_ids))
    for size in sizes:
        size = min(size, len(train_ids))
        accs = []
        for seed in range(3):
            subset = train_ids[:size]
            m = torch.tensor([g in subset for g in groups.tolist()])
            mdl = train_model(X[m], Y[m], epochs=args.epochs, seed=seed)
            res = evaluate(mdl, X[va], Y[va])
            accs.append(res['sign_accuracy'] or 0.0)
        mean = sum(accs) / len(accs)
        curve.append({'train_episodes': size, 'sign_accuracy': round(mean, 3),
                      'runs': [round(a, 3) for a in accs]})
        print(f'  {size:2d} 集 -> {mean:.3f}  {[round(a,3) for a in accs]}')
    svg_curve(curve, out / 'curve.svg')

    torch.save({'state_dict': model.state_dict(), 'axes': list(AXES),
                'obs_dim': OBS_DIM, 'delta_scale': DELTA_SCALE,
                'axes': list(AXES),
                'prev_action': bool(args.prev_action),
                'relative_obs': bool(args.relative_obs), 'obs_keys': args.obs}, out / 'model.pt')
    report = {'session': str(args.session_dir) if not cross else
              f'位置{args.train_pos}→位置{args.val_pos}',
              'cross_position': cross, 'episodes': len(set(groups.tolist())),
              'train_episodes': len(train_ids), 'val_episodes': len(val_ids),
              'train_transitions': int(tr.sum()), 'val_transitions': int(va.sum()),
              'epochs': args.epochs, 'train': train_metrics, 'val': val_metrics,
              'baseline': floor, 'val_endpoint_drift': drift,
              'learning_curve': curve,
              'seconds': round(time.monotonic() - started, 1)}
    (out / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print(f'\n模型与报告写入 {out}  用时 {report["seconds"]} s')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
