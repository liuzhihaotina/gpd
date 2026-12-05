#!/usr/bin/env python3
"""How noisy is one teacher sample?  (the evidence for / against a 3-sample median)

For every frame of the held-out policy set, draw N samples from the flow policy and
look at the spread of the *first* action (the only one the robot executes with
chunk=2).  Reports:
  * per-dimension std across samples (pulse)
  * how often the median of 3 differs from a single draw by >10 pulse
  * how often a draw lands outside the demonstrated envelope vs the median

    python3 variance_probe.py --episodes 20 --samples 3
"""
from __future__ import annotations

import argparse
import csv
import json
import pathlib
import sys

import numpy as np

sys.path.insert(0, '/root/autodl-tmp/sla')
from eval_edge import obs_of, ORDER                     # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', type=pathlib.Path,
                    default=pathlib.Path('/root/autodl-tmp/sla/data/eval/eval_episodes'))
    ap.add_argument('--ckpt', default='/root/autodl-tmp/sla/ckpt/train_ours/ours20a/29999')
    ap.add_argument('--episodes', type=int, default=20)
    ap.add_argument('--samples', type=int, default=3)
    args = ap.parse_args()

    from openpi.policies import policy_config
    from openpi.training import config as _config
    cfg = _config.get_config('train_ours')
    policy = policy_config.create_trained_policy(
        cfg, args.ckpt, repack_transforms=cfg.data.repack_transforms)

    rows = list(csv.DictReader(open(args.data / 'index.csv')))[: args.episodes]
    first = []            # (samples, 6) first action of each frame
    for r in rows:
        ep = args.data / r['id']
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        for s in steps[:3]:                     # 前 3 帧足够，采样式方差与时间无关
            draws = []
            for _ in range(args.samples):
                a = np.asarray(policy.infer(obs_of(ep, s))['actions'][0]) * 1000.0
                draws.append(a[:6])
            first.append(np.stack(draws))
    A = np.stack(first)                          # (frames, samples, 6)
    print(f'{len(A)} 帧 × {args.samples} 采样')

    std = A.std(axis=1)                          # (frames, 6)
    print('\n逐维采样标准差（pulse）  中位 / p90')
    for i, ax in enumerate(ORDER):
        print(f'  ID{ax}: {np.median(std[:, i]):6.1f} / {np.percentile(std[:, i], 90):6.1f}')

    med = np.median(A, axis=1)
    single = A[:, 0, :]
    diff = np.abs(single - med)
    print(f'\n单次 vs 3 次中位：均值 {diff.mean():.1f} pulse   '
          f'>10 pulse 的比例 {(diff > 10).mean():.1%}   >25 pulse {(diff > 25).mean():.1%}')

    # 包络（run_recorded_sequence.py）
    env = {'1': (165, 655), '2': (145, 875), '3': (95, 855), '4': (135, 1000),
           '5': (135, 875), '6': (125, 875)}
    def outside(v):
        bad = 0
        for i, ax in enumerate(ORDER):
            lo, hi = env[ax]
            bad += int(not (lo <= v[i] <= hi))
        return bad > 0
    o_single = np.mean([outside(s) for s in single])
    o_med = np.mean([outside(m) for m in med])
    print(f'包络外比例：单次 {o_single:.1%}   3 次中位 {o_med:.1%}')


if __name__ == '__main__':
    main()
