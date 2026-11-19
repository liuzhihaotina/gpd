#!/usr/bin/env python3
"""Did every recorded step get an external-camera frame? Run after each collection batch.

    python3 scripts/check_ext_coverage.py                # today
    python3 scripts/check_ext_coverage.py --since 20261114
    python3 scripts/check_ext_coverage.py --fix-report   # just the summary line

An episode is "complete" when steps.jsonl has one image_ext per snapshot AND the file exists.
Missing external frames are not fatal (the episode still trains with the wrist view in
cam_high), but they lose the third-person signal, so they should be visible early.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default=time.strftime('%Y%m%d'))
    args = ap.parse_args()

    root = ROOT / 'data/collect'
    bad, ok, total = [], 0, 0
    for steps in sorted(root.glob('*/*/*/steps.jsonl')):
        if not steps.parent.parent.parent.name.startswith(args.since[:6]):
            continue
        ep = steps.parent
        if ep.parent.name not in ('episodes', 'pending', 'rejected'):
            continue
        name = ep.parent.parent.parent.name[:6] + '/' + ep.name
        if not name.split('/')[1].startswith(args.since):
            continue
        rows = [json.loads(l) for l in steps.read_text().splitlines() if l.strip()]
        snaps = [r for r in rows if r.get('kind') == 'snapshot']
        with_ext = [r for r in snaps if r.get('image_ext') and (ep / r['image_ext']).exists()]
        reused = [r for r in snaps if r.get('image_ext_reused')]
        total += 1
        if len(with_ext) == len(snaps):
            ok += 1
            if reused:
                print(f'  {name}: {len(reused)} 帧沿用上一步的外部图（静态相机，可接受）')
        else:
            bad.append((name, len(with_ext), len(snaps)))

    print(f'{args.since}: {total} 集，外部图完整 {ok} 集，缺失 {len(bad)} 集')
    for name, a, b in bad:
        print(f'  {name}  {a}/{b} 帧有外部图')
    return 0 if not bad else 1


if __name__ == '__main__':
    raise SystemExit(main())
