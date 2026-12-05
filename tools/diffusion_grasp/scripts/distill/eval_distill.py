#!/usr/bin/env python3
"""Per-dim error of the distilled student, in pulses, against teacher and demo.

    python3 eval_distill.py --ckpt ckpt/student_safe_w64.pt

Reports MAE per dimension (order 2,3,4,5,6,1) for:
  student vs teacher   (distillation fidelity - what the HEF will inherit)
  student vs demo      (end quality)
  teacher vs demo      (reference: how far the teacher itself is)
Also prints the gripper open/close decision accuracy (threshold mid-range).
"""
from __future__ import annotations
import argparse, json, pathlib
import numpy as np
import torch

from train_distill import build_net, Safe, load_shard, H, D, S

NAMES = ('ID2', 'ID3', 'ID4', 'ID5', 'ID6', 'ID1')


def denorm(y: np.ndarray, ns: dict) -> np.ndarray:
    """normalised (N,H,6) -> pulses; pose dims are deltas, last is absolute grip."""
    lo = np.array(ns['delta']['min'] + [ns['grip']['min']])
    hi = np.array(ns['delta']['max'] + [ns['grip']['max']])
    return ((y + 1) / 2) * (hi - lo) + lo


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/ckpt/student_safe_w64.pt'))
    ap.add_argument('--shards', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/distill/student_shards'))
    ap.add_argument('--val-every', type=int, default=20, help='每 N 行取 1 行做验证')
    ap.add_argument('--only-depth', action='store_true',
                    help='只在第 3 槽真是深度的那些行上评估（需要分片带 has_depth）')
    ap.add_argument('--holdout-episodes', type=int, default=0,
                    help='>0 就只用按 episode 留出的那些集（与训练同一 seed）')
    ap.add_argument('--split-seed', type=int, default=0)
    args = ap.parse_args()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'

    ck = torch.load(args.ckpt, map_location=dev, weights_only=False)
    ns = ck['norm']
    net = build_net(ck.get('net', 'safe'), ck['width'], ck.get('in_ch', 12),
                    ck.get('readout', 'gap'), ck.get('k', 8), False).to(dev)
    net.load_state_dict(ck['state']); net.eval()

    files = sorted(args.shards.glob('shard_*.npz'))
    hold = None
    if args.holdout_episodes > 0:
        eps = sorted(set(np.concatenate([np.asarray(np.load(f, allow_pickle=True)['ep'], dtype=str)
                                         for f in files]).tolist()))
        rng = np.random.default_rng(args.split_seed)
        hold = set(rng.choice(eps, size=min(args.holdout_episodes, len(eps)),
                              replace=False).tolist())
        print(f'只评估留出的 {len(hold)} 个 episode')

    X, Yg, Yt = [], [], []
    for f in files:
        x, a, b, _uv = load_shard(f, ns)
        if hold is None:
            X.append(x[::args.val_every]); Yg.append(a[::args.val_every]); Yt.append(b[::args.val_every])
        else:
            zz = np.load(f, allow_pickle=True)
            ep = np.asarray(zz['ep'], dtype=str)
            m = np.isin(ep, list(hold))
            if args.only_depth and 'has_depth' in zz.files:
                m &= np.asarray(zz['has_depth']).astype(bool)
            X.append(x[torch.from_numpy(m)]); Yg.append(a[torch.from_numpy(m)])
            Yt.append(b[torch.from_numpy(m)])
    X = torch.cat(X); Yg = torch.cat(Yg).numpy(); Yt = torch.cat(Yt).numpy()
    with torch.no_grad():
        P = net(X.to(dev)).cpu().numpy()
    print(f'{len(X)} 验证行  width {ck["width"]}  val(loss) {ck.get("val"):.4f}')

    pg, pt, gt = denorm(P, ns), denorm(Yt, ns), denorm(Yg, ns)
    rows = [('student-teacher', np.abs(pg - pt)), ('student-demo', np.abs(pg - gt)),
            ('teacher-demo', np.abs(pt - gt))]
    print(f"\n{'指标':<16}" + ''.join(f'{n:>8s}' for n in NAMES) + f"{'均值':>8s}")
    for name, e in rows:
        per = e.reshape(-1, D).mean(0) * 1000      # pulses
        print(f'{name:<16}' + ''.join(f'{v:8.1f}' for v in per) + f'{per.mean():8.1f}')

    # 夹爪开合判定（阈值取训练分布中点）
    thr = (ns['grip']['min'] + ns['grip']['max']) / 2
    for name, a in (('student', pg), ('teacher', pt)):
        acc = ((a[..., :, 5] > thr) == (gt[..., :, 5] > thr)).mean()
        print(f'{name:<8} 夹爪开合一致率 {acc:.1%}')


if __name__ == '__main__':
    main()
