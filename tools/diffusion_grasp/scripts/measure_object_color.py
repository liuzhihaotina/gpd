#!/usr/bin/env python3
"""Measure an object's HSV from existing episode frames and print a ready-to-paste preset.

    python3 scripts/measure_object_color.py --object red_cylinder_30mm
    python3 scripts/measure_object_color.py --object blue_cuboid_30mm --frames 6

Guessing from the object's NAME has been wrong three times (green block was teal, the blue
cuboid sat at H 230 deg, the red cylinder at 353 deg instead of 0). This measures instead.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent


def hue_hist(h, s, v, min_sat=100, min_val=30):
    m = (s >= min_sat) & (v >= min_val)
    if m.sum() < 500:
        return None
    hist, edges = np.histogram(h[m], bins=36, range=(0, 360))
    return hist, edges


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object', required=True)
    ap.add_argument('--frames', type=int, default=4)
    args = ap.parse_args()

    rows = [r['id'] for r in csv.DictReader(open(ROOT / 'data/episodes/index.csv'))
            if r['object'] == args.object]
    if not rows:
        raise SystemExit(f'data/episodes/index.csv 里没有 {args.object}')
    picked = rows[:3]
    total = np.zeros(36)
    for rid in picked:
        steps = [json.loads(l) for l in open(ROOT / 'data/episodes' / rid / 'steps.jsonl') if l.strip()]
        for k in range(min(args.frames, len(steps))):
            f = ROOT / 'data/episodes' / rid / 'frames' / steps[k]['frame']
            if not f.exists():
                continue
            a = np.asarray(Image.open(f).convert('HSV'), dtype=int)
            r = hue_hist(a[..., 0] * 360 / 255, a[..., 1], a[..., 2])
            if r:
                total += r[0]
    if total.sum() == 0:
        raise SystemExit('这些帧里没有高饱和像素')
    top = np.argsort(total)[-3:][::-1]
    print(f'{args.object}: 采样 {len(picked)} 集')
    for i in top:
        lo, hi = i * 10, i * 10 + 10
        share = total[i] / total.sum()
        print(f'  H {lo:3d}-{hi:3d}°  {share:5.1%}')
    best = top[0]
    lo, hi = best * 10 - 5, best * 10 + 15
    print(f'\n建议预设: [( {max(0, lo):.0f}, {min(360, hi):.0f}, 120, 30 )]   ' +
          ('  ← 红色跨界，再加一段 (345,360)' if best in (0, 35) else ''))


if __name__ == '__main__':
    main()
