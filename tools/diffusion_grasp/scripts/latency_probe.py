#!/usr/bin/env python3
"""Latency probe for a locally served SLA/pi0.5 policy.

Loads the policy in-process (no websocket) and times per-frame inference on real
frames from the eval set, reporting p50/p90/p99 and the XLA compile time.

    python3 scripts/latency_probe.py --ckpt models/ours20a_29999 --frames 50
"""
from __future__ import annotations

import argparse
import csv
import json
import pathlib
import statistics as st
import time

import numpy as np
from PIL import Image

ORDER = ('2', '3', '4', '5', '6', '1')


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', default='models/ours20a_29999')
    ap.add_argument('--data', default='data/eval_episodes')
    ap.add_argument('--frames', type=int, default=50)
    ap.add_argument('--config', default='train_ours')
    args = ap.parse_args()

    from openpi.training import config as _config
    from openpi.policies import policy_config

    t0 = time.time()
    cfg = _config.get_config(args.config)
    policy = policy_config.create_trained_policy(cfg, args.ckpt,
                                                 repack_transforms=cfg.data.repack_transforms)
    print(f'policy loaded in {time.time()-t0:.1f}s', flush=True)

    rows = list(csv.DictReader(open(pathlib.Path(args.data) / 'index.csv')))
    frames = []
    for r in rows:
        ep = pathlib.Path(args.data) / r['id']
        steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
        for s in steps:
            img = ep / 'frames' / s['frame']
            ext = ep / 'frames' / (s.get('frame_ext') or s['frame'])
            if not img.exists():
                continue
            frames.append((img, ext if ext.exists() else None, s))
            if len(frames) >= args.frames:
                break
        if len(frames) >= args.frames:
            break
    print(f'{len(frames)} frames', flush=True)

    def obs(img, ext, s):
        w = np.asarray(Image.open(img).convert('RGB'))
        return {
            'observation.images.cam_high': (np.asarray(Image.open(ext).convert('RGB'))
                                            if ext is not None else np.zeros((480, 848, 3), np.uint8)),
            'observation.images.cam_left_wrist': w,
            'observation.images.cam_right_wrist': w,
            'observation.state': np.array([float(s['axes'][k]) / 1000.0 for k in ORDER], np.float32),
            'action': np.zeros((50, 6), np.float32),
            'prompt': 'grasp the object on the table',
        }

    # warmup（XLA 编译）
    t1 = time.time()
    policy.infer(obs(*frames[0]))
    print(f'first inference (compile+warmup) {time.time()-t1:.1f}s', flush=True)

    times = []
    for img, ext, s in frames:
        t = time.time()
        out = policy.infer(obs(img, ext, s))
        times.append((time.time() - t) * 1000)
    a = np.array(times)
    print(f'\nper-frame ms: p50 {np.percentile(a,50):.0f}  p90 {np.percentile(a,90):.0f}  '
          f'p99 {np.percentile(a,99):.0f}  min {a.min():.0f}  max {a.max():.0f}', flush=True)
    print(f'=> {1000/np.percentile(a,50):.1f} Hz replanning', flush=True)


if __name__ == '__main__':
    main()
