#!/usr/bin/env python3
"""Fit (u, v) -> demonstrated TOOL POINT (x, z) per object.

    python3 scripts/fit_close_toolpoint.py            # fit + leave-one-out report
    python3 scripts/fit_close_toolpoint.py --write    # save data/close_toolpoint_fit.json

Why tool point and not joints: a 5-DOF arm reaches the same (u, v) with many joint
combinations, so a joint-space fit over (u, v) has 30-40 pulse LOO error even with 96
episodes (ID3 and ID4 trade off against each other). The task only constrains where the
jaws are, so fit that; run_v2 then takes an IK solution near the current pose.

Units: u, v in pixels; x, z in millimetres relative to the arm base (z measured from the
same model as the height guard).
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import arm_kinematics as K                               # noqa: E402
import collect_one as CO                                  # noqa: E402


def close_pose(ep: Path):
    """Joint vector at the first step where the jaws start closing, or None."""
    steps = [json.loads(l) for l in (ep / 'steps.jsonl').open() if l.strip()]
    if not steps:
        return None
    post = [{k: s['axes'][k] + s['delta'][k] for k in '123456'} for s in steps]
    i0 = post[0]['1']
    for j, p in enumerate(post):
        if p['1'] - i0 > 50:
            return {k: int(round(p[k])) for k in '123456'}
    return None


def samples(obj: str):
    rows = [r for r in csv.DictReader((ROOT / 'data/episodes/index.csv').open()) if r['object'] == obj]
    place = CO.episode_placements(obj)
    out = []
    for r in rows:
        m = re.search(r'(\d{8}_\d{6})', r['id'])
        key = m.group(1) if m else r['id']
        if key not in place:
            continue
        pose = close_pose(ROOT / 'data/episodes' / r['id'])
        if pose is None:
            continue
        x, _y, z = K.fk(pose)[:3]
        u, v = place[key]
        out.append((u, v, x * 1000.0, z * 1000.0, pose['3']))
    return np.array(out, dtype=float)


def design(u, v):
    return np.array([u, v, u * v, u * u, v * v, 1.0])


def fit(a):
    A = np.stack([design(*row[:2]) for row in a])
    return np.linalg.lstsq(A, a[:, 2:4], rcond=None)[0]


def loo(a):
    err = []
    for i in range(len(a)):
        m = np.ones(len(a), bool); m[i] = False
        c = fit(a[m])
        pred = design(a[i, 0], a[i, 1]) @ c
        err.append(pred - a[i, 2:4])
    e = np.array(err)
    return np.abs(e).mean(0), np.abs(e).max(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--min-episodes', type=int, default=15)
    args = ap.parse_args()

    objs = sorted({r['object'] for r in csv.DictReader((ROOT / 'data/episodes/index.csv').open())})
    table, ranges = {}, {}
    for obj in objs:
        a = samples(obj)
        if len(a) < args.min_episodes:
            continue
        c = fit(a)
        mae, mx = loo(a)
        ranges[obj] = {'ID3_min': int(np.percentile(a[:, 4], 1)) - 15,
                       'ID3_max': int(np.percentile(a[:, 4], 95)) + 15, 'n': len(a)}
        table[obj] = {'coef': c.tolist(), 'n': len(a),
                      'loo_mae_mm': {'x': round(float(mae[0]), 1), 'z': round(float(mae[1]), 1)},
                      'loo_max_mm': {'x': round(float(mx[0]), 1), 'z': round(float(mx[1]), 1)}}
        print(f'{obj:26s} n={len(a):3d}  LOO 平均误差 x {mae[0]:4.1f} mm  z {mae[1]:4.1f} mm'
              f'   ID3 {ranges[obj]["ID3_min"]}-{ranges[obj]["ID3_max"]}')
    if args.write:
        (ROOT / 'data/close_toolpoint_fit.json').write_text(json.dumps(table, indent=0))
        # Absolute ID3 envelope: the demonstrated close poses never press the wrist beyond
        # p95+15, and letting the policy go there is how the tip ends up at z 4 mm on the
        # table (2026-11-18 11:25, ID3 307 on the red block).
        (ROOT / 'data/close_id3_range.json').write_text(json.dumps(ranges, indent=0))
        print(f'写了 data/close_toolpoint_fit.json（{len(table)} 个物体）')


if __name__ == '__main__':
    main()
