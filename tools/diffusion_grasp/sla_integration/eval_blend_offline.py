#!/usr/bin/env python3
"""Offline check of the inference-side blending: does it smooth without biasing?

    python3 eval_blend_offline.py --ckpt <ckpt> --config train_ours_ft --blend 4 --label ours8

Runs the policy teacher-forced over the recorded evaluation episodes and compares, per episode:

  tracking error  mean |predicted next pose - recorded next pose|         (bias)
  jitter          mean |(a[t] - a[t-1]) - (a[t-1] - a[t-2])|              (smoothness)

The blended action at time t is the recency-weighted average of what every recent call predicted
FOR THAT SAME TIME (w = exp(-(t-k)/tau)), which is exactly what run_v2 --blend does at runtime.
If blending is healthy it should reduce jitter noticeably while leaving tracking error flat.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

ORDER = ("2", "3", "4", "5", "6", "1")
PROMPT = "grasp the object on the table"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--config', default='train_ours_ft')
    ap.add_argument('--data', type=Path, default=Path('/root/autodl-tmp/sla/dg/eval_episodes'))
    ap.add_argument('--blend', type=int, default=4)
    ap.add_argument('--tau', type=float, default=1.0)
    ap.add_argument('--limit', type=int, default=20)
    ap.add_argument('--label', default='')
    args = ap.parse_args()

    from openpi.training import config as _config
    from openpi.policies import policy_config
    cfg = _config.get_config(args.config)
    policy = policy_config.create_trained_policy(cfg, args.ckpt,
                                                 repack_transforms=cfg.data.repack_transforms)

    rows = list(csv.DictReader((args.data / 'index.csv').open()))[:args.limit]
    track_raw, track_bl, jit_raw, jit_bl = [], [], [], []

    for r in rows:
        ep = args.data / r['id']
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        if len(steps) < 4:
            continue
        preds = []          # list of (i, 50x6 absolute poses)
        truth = []
        for s in steps:
            img = np.asarray(Image.open(ep / 'frames' / s['frame']).convert('RGB'))
            ext_name = s.get('image_ext') or s.get('frame_ext')
            ext = ep / 'frames' / ext_name if ext_name else None
            high = (np.asarray(Image.open(ext).convert('RGB'))
                    if ext is not None and ext.exists() else np.zeros((480, 848, 3), np.uint8))
            obs = {
                'observation.images.cam_high': high,
                'observation.images.cam_left_wrist': img,
                'observation.images.cam_right_wrist': img,
                'observation.state': np.array([float(s['axes'][k]) / 1000.0 for k in ORDER],
                                              np.float32),
                'action': np.zeros((50, 6), np.float32),
                'prompt': PROMPT,
            }
            act = np.asarray(policy.infer(obs)['actions']) * 1000.0
            base = np.array([float(s['axes'][k]) for k in ORDER])
            preds.append(act.copy())        # act rows are already absolute poses in pulses
            truth.append(np.array([float(s['axes'][k]) + float(s['delta'][k]) for k in ORDER]))

        raw = np.array([p[0] for p in preds])                     # first step of each call
        bl = []
        for i in range(len(preds)):
            num = np.zeros(6); den = 0.0
            for k in range(max(0, i - args.blend + 1), i + 1):
                if i - k < len(preds[k]):
                    w = math.exp(-(i - k) / args.tau)
                    num += w * preds[k][i - k]
                    den += w
            bl.append(num / den if den else raw[i])
        bl = np.array(bl)
        truth = np.array(truth)

        n = min(len(raw), len(truth))
        track_raw.append(np.abs(raw[:n] - truth[:n]).mean())
        track_bl.append(np.abs(bl[:n] - truth[:n]).mean())
        if n >= 3:
            jit_raw.append(np.abs(np.diff(raw[:n], 2, axis=0)).mean())
            jit_bl.append(np.abs(np.diff(bl[:n], 2, axis=0)).mean())

    print(f'{args.label or args.ckpt}  blend={args.blend} tau={args.tau}  集数 {len(track_raw)}')
    print(f'  跟踪误差（越小越忠实）  无混合 {np.mean(track_raw):6.2f}   混合 {np.mean(track_bl):6.2f}'
          f'   变化 {100 * (np.mean(track_bl) / np.mean(track_raw) - 1):+.0f}%')
    print(f'  抖动（越小越平滑）      无混合 {np.mean(jit_raw):6.2f}   混合 {np.mean(jit_bl):6.2f}'
          f'   变化 {100 * (np.mean(jit_bl) / np.mean(jit_raw) - 1):+.0f}%')


if __name__ == '__main__':
    main()
